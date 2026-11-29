#!/usr/bin/env python3
"""Real-robot Nav2 (SmacPlanner2D + RegulatedPurePursuit) executor for T800 Pro.

Runs real Nav2 lifecycle nodes using the private /home/ubuntu/embuddy_nav2_overlay
environment, bridges live map_localizer pose & filtered 3D obstacles into Nav2,
adapts Nav2 cmd_vel through a T800 Pro deadband/coast velocity adapter, and
retains all factory safety gates (gamepad takeover, rl_basic, head/waist hold,
pose step guard, 100Hz independent command writer).
"""
import argparse
import copy
import fcntl
import hashlib
import json
import math
import os
import signal
import subprocess
import tempfile
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from map_bundle import verify_bundle
from motion_jog_guard import ZERO, inhibit
from navigation_feedback import PoseTransformPairs
from navigation_policy import load_policy
from navigation_pose_guard import pose_step_fault
from predictive_turn import PredictiveTurn
from t800_vel_adapter import adapt_nav2_cmd, load_nav2_tour_config
from embuddy_mapping.cloud_exclusion import FILTERED_TOPIC


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class LiveNav2Stack:
    """Manages private Nav2 map_server / planner_server / controller_server."""

    def __init__(self, node, spin_once, map_yaml, work_dir, radius=None, tour_cfg=None):
        self.node = node
        self.spin_once = spin_once
        self.work_dir = Path(work_dir)
        self.work_dir.mkdir(parents=True, exist_ok=True)
        self.processes = []
        self.logs = []
        self.planner = None
        self.controller = None
        self.follow_handle = None

        cfg = tour_cfg or load_nav2_tour_config()
        g_cfg = cfg['global_costmap']
        l_cfg = cfg['local_costmap']
        c_cfg = cfg['controller']

        obs_layer = {
            'plugin': 'nav2_costmap_2d::ObstacleLayer',
            'enabled': True,
            'observation_sources': 'points',
            'points': {
                'topic': '/embuddy/nav2_live/obstacles',
                'data_type': 'PointCloud2',
                'marking': True,
                'clearing': True,
                'min_obstacle_height': float(l_cfg['min_obstacle_height']),
                'max_obstacle_height': float(l_cfg['max_obstacle_height']),
                'obstacle_max_range': float(l_cfg['obstacle_max_range']),
                'raytrace_max_range': float(l_cfg['raytrace_max_range']),
            },
        }
        # Static-wall protection in global_costmap (keep robot well away from hard walls)
        common = {
            'global_frame': 'embuddy_nav2/map',
            'robot_base_frame': 'embuddy_nav2/base_link',
            'use_sim_time': False,
            'update_frequency': 5.0,
            'publish_frequency': 2.0,
            'robot_radius': float(g_cfg['robot_radius'] if radius is None else max(radius, g_cfg['robot_radius'])),
            'resolution': 0.05,
            'track_unknown_space': True,
            'transform_tolerance': 0.5,
            'plugins': ['static_layer', 'obstacle_layer', 'inflation_layer'],
            'static_layer': {
                'plugin': 'nav2_costmap_2d::StaticLayer',
                'map_topic': '/embuddy/nav2_live/map',
                'map_subscribe_transient_local': True,
            },
            'obstacle_layer': copy.deepcopy(obs_layer),
            'inflation_layer': {
                'plugin': 'nav2_costmap_2d::InflationLayer',
                'inflation_radius': float(g_cfg['inflation_radius']),
                'cost_scaling_factor': float(g_cfg['cost_scaling_factor']),
            },
        }
        # Dynamic-person agility in local_costmap (near-range 2.8m, tighter margin for smooth passing)
        local = copy.deepcopy(common)
        local['rolling_window'] = True
        local['width'] = int(l_cfg['width'])
        local['height'] = int(l_cfg['height'])
        local['robot_radius'] = float(l_cfg['robot_radius'])
        local['inflation_layer'] = {
            'plugin': 'nav2_costmap_2d::InflationLayer',
            'inflation_radius': float(l_cfg['inflation_radius']),
            'cost_scaling_factor': float(l_cfg['cost_scaling_factor']),
        }
        local['plugins'] = ['obstacle_layer', 'inflation_layer']
        local.pop('static_layer', None)
        params = {
            'map_server': {
                'ros__parameters': {
                    'yaml_filename': str(Path(map_yaml).resolve()),
                    'topic_name': '/embuddy/nav2_live/map',
                    'frame_id': 'embuddy_nav2/map',
                    'use_sim_time': False,
                }
            },
            'planner_server': {
                'ros__parameters': {
                    'use_sim_time': False,
                    'planner_plugins': ['GridBased'],
                    'GridBased': {
                        'plugin': 'nav2_smac_planner/SmacPlanner2D',
                        'allow_unknown': False,
                        'tolerance': 0.25,
                        'max_planning_time': 1.5,
                    },
                }
            },
            'global_costmap': {'global_costmap': {'ros__parameters': common}},
            'local_costmap': {'local_costmap': {'ros__parameters': local}},
            'controller_server': {
                'ros__parameters': {
                    'use_sim_time': False,
                    'controller_frequency': 10.0,
                    'odom_topic': '/embuddy/nav2_live/odom',
                    'progress_checker_plugin': 'progress_checker',
                    'goal_checker_plugins': ['goal_checker'],
                    'controller_plugins': ['FollowPath'],
                    'progress_checker': {
                        'plugin': 'nav2_controller::SimpleProgressChecker',
                        'required_movement_radius': 0.15,
                        'movement_time_allowance': float(c_cfg['movement_time_allowance']),
                    },
                    'goal_checker': {
                        'plugin': 'nav2_controller::SimpleGoalChecker',
                        'xy_goal_tolerance': 0.25,
                        'yaw_goal_tolerance': math.radians(25.0),
                        'stateful': True,
                    },
                    'FollowPath': {
                        'plugin': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
                        'desired_linear_vel': float(c_cfg['desired_linear_vel']),
                        'lookahead_dist': float(c_cfg['lookahead_dist']),
                        'min_lookahead_dist': float(c_cfg['min_lookahead_dist']),
                        'max_lookahead_dist': float(c_cfg['max_lookahead_dist']),
                        'lookahead_time': float(c_cfg['lookahead_time']),
                        'use_velocity_scaled_lookahead_dist': True,
                        'use_rotate_to_heading': True,
                        'rotate_to_heading_angular_vel': float(c_cfg['rotate_to_heading_angular_vel']),
                        'rotate_to_heading_min_angle': float(c_cfg['rotate_to_heading_min_angle']),
                        'min_approach_linear_velocity': float(c_cfg['min_approach_linear_velocity']),
                        'use_cost_regulated_linear_velocity_scaling': True,
                        'cost_scaling_dist': float(c_cfg['cost_scaling_dist']),
                        'cost_scaling_gain': float(c_cfg['cost_scaling_gain']),
                        'use_collision_detection': True,
                        'max_allowed_time_to_collision_up_to_carrot': float(c_cfg['max_allowed_time_to_collision_up_to_carrot']),
                    },
                }
            },
        }
        self.params_file = self.work_dir / 'nav2_live_params.yaml'
        self.params_file.write_text(yaml.safe_dump(params, sort_keys=False))

    def _wait(self, future, timeout=20.0):
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end:
            self.spin_once()
        if not future.done():
            raise TimeoutError('Nav2 service/action timeout')
        return future.result()

    def start(self):
        from lifecycle_msgs.msg import Transition
        from lifecycle_msgs.srv import ChangeState
        from nav2_msgs.action import ComputePathToPose, FollowPath
        from rclpy.action import ActionClient

        nodes = [
            ('nav2_map_server', 'map_server'),
            ('nav2_planner', 'planner_server'),
            ('nav2_controller', 'controller_server'),
        ]
        # Launch all 3 Nav2 processes in parallel to cut cold-start latency in half
        for pkg, exe in nodes:
            log = (self.work_dir / f'{exe}.log').open('w')
            self.logs.append(log)
            cmd = [
                'ros2', 'run', pkg, exe,
                '--ros-args',
                '--params-file', str(self.params_file),
                '-r', 'cmd_vel:=/embuddy/nav2_live/cmd_vel',
                '-r', 'map:=/embuddy/nav2_live/map',
            ]
            self.processes.append(
                subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            )

        for _, exe in nodes:
            client = self.node.create_client(ChangeState, f'/{exe}/change_state')
            end = time.monotonic() + 20.0
            while not client.service_is_ready() and time.monotonic() < end:
                self.spin_once()
            if not client.service_is_ready():
                raise RuntimeError(f'Nav2 {exe} did not start')
            for trans in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                req = ChangeState.Request()
                req.transition.id = trans
                if not self._wait(client.call_async(req), 25.0).success:
                    raise RuntimeError(f'Nav2 {exe} lifecycle transition failed')
            self.node.destroy_client(client)

        self.planner = ActionClient(self.node, ComputePathToPose, 'compute_path_to_pose')
        self.controller = ActionClient(self.node, FollowPath, 'follow_path')
        end = time.monotonic() + 10.0
        while not (self.planner.server_is_ready() and self.controller.server_is_ready()) and time.monotonic() < end:
            self.spin_once()
        if not (self.planner.server_is_ready() and self.controller.server_is_ready()):
            raise RuntimeError('Nav2 action servers unavailable')

    def _pose_msg(self, pose):
        from geometry_msgs.msg import PoseStamped
        m = PoseStamped()
        m.header.frame_id = 'embuddy_nav2/map'
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.pose.position.x = float(pose[0])
        m.pose.position.y = float(pose[1])
        m.pose.orientation.z = math.sin(float(pose[2]) / 2.0)
        m.pose.orientation.w = math.cos(float(pose[2]) / 2.0)
        return m

    def plan(self, start_pose, goal_pose):
        from nav2_msgs.action import ComputePathToPose
        req = ComputePathToPose.Goal()
        req.start = self._pose_msg(start_pose)
        req.goal = self._pose_msg(goal_pose)
        req.use_start = True
        req.planner_id = 'GridBased'
        handle = self._wait(self.planner.send_goal_async(req), 10.0)
        if not handle.accepted:
            raise RuntimeError('Nav2 SmacPlanner2D rejected goal')
        res = self._wait(handle.get_result_async(), 10.0)
        if res.status != 4 or not res.result.path.poses:
            raise RuntimeError('No Nav2 path to goal')
        poses = res.result.path.poses
        for idx, ps in enumerate(poses):
            if idx + 1 < len(poses):
                dx = poses[idx + 1].pose.position.x - ps.pose.position.x
                dy = poses[idx + 1].pose.position.y - ps.pose.position.y
                yaw = math.atan2(dy, dx) if (dx * dx + dy * dy) > 1e-8 else float(goal_pose[2])
            else:
                yaw = float(goal_pose[2])
            ps.pose.orientation.x = 0.0
            ps.pose.orientation.y = 0.0
            ps.pose.orientation.z = math.sin(yaw / 2.0)
            ps.pose.orientation.w = math.cos(yaw / 2.0)
        return res.result.path

    def start_follow(self, path):
        from nav2_msgs.action import FollowPath
        req = FollowPath.Goal()
        req.path = path
        req.controller_id = 'FollowPath'
        req.goal_checker_id = 'goal_checker'
        handle = self._wait(self.controller.send_goal_async(req), 10.0)
        if not handle.accepted:
            raise RuntimeError('Nav2 FollowPath rejected path')
        self.follow_handle = handle
        return handle

    def cancel_follow(self):
        if self.follow_handle is not None:
            try:
                self._wait(self.follow_handle.cancel_goal_async(), 5.0)
            except Exception:
                pass
            self.follow_handle = None

    def clear_costmaps(self):
        """清除全局与局部代价地图中的历史行人残影，防止行人走开后残留空气墙"""
        try:
            from nav2_msgs.srv import ClearEntireCostmap
            for srv_name in (
                '/global_costmap/clear_entirely_global_costmap',
                '/local_costmap/clear_entirely_local_costmap',
            ):
                cli = self.node.create_client(ClearEntireCostmap, srv_name)
                if cli.service_is_ready():
                    try:
                        self._wait(cli.call_async(ClearEntireCostmap.Request()), 2.0)
                    except Exception:
                        pass
                self.node.destroy_client(cli)
        except Exception:
            pass

    def close(self):
        for proc in self.processes:
            if proc.poll() is None:
                try:
                    os.killpg(proc.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
        for proc in self.processes:
            try:
                proc.wait(timeout=6)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(proc.pid, signal.SIGTERM)
                    proc.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(proc.pid, signal.SIGKILL)
                        proc.wait(timeout=2)
                    except Exception:
                        pass
                except Exception:
                    pass
        for log in self.logs:
            try:
                log.close()
            except Exception:
                pass


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('map', type=Path)
    p.add_argument('--goal', nargs=3, type=float, required=True, metavar=('X', 'Y', 'YAW'))
    p.add_argument('--execute', action='store_true')
    p.add_argument('--position-tolerance', type=float, default=0.80)
    p.add_argument('--heading-tolerance', type=float, default=math.radians(25.0))
    p.add_argument('--hold-sec', type=float, default=1.5)
    p.add_argument('--seconds', type=float, default=180.0)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--route-request', type=Path, default=None)
    p.add_argument('--progress-output', type=Path, default=None)
    p.add_argument('--skip-script', action='store_true')
    # Accept and ignore legacy flags passed by route_execution
    p.add_argument('--saved-point', action='store_true')
    p.add_argument('--guided-tour', action='store_true')
    a = p.parse_args()

    root = Path(__file__).resolve().parents[1]
    product = os.environ.get('PRODUCT', 't800pro')
    bundle = json.loads((a.map / 'map_bundle.json').read_text())
    verify_bundle(a.map, bundle)
    policy = load_policy()
    machine = hashlib.sha256(Path('/etc/machine-id').read_bytes()).hexdigest()
    chain = json.loads((root / 'src/embuddy_perception/config' / ('t800pro_head_chain.json' if product == 't800pro' else 't800_head_chain.json')).read_text())

    from embuddy_mapping.cloud_accumulator import xyz_view
    from embuddy_mapping.registration import pose_matrix, transform_points
    from embuddy_perception.head_mount_audit import base_to_imu
    import rclpy
    from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
    from interface_protocol.msg import BodyVelCmd, GamepadKeys, JointCommand, JointState, MotionState, MotionStateRequest
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import PointCloud2, PointField
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage

    lockfile = open('/tmp/embuddy_motion_control.lock', 'a')
    fcntl.flock(lockfile, fcntl.LOCK_EX | fcntl.LOCK_NB)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = Node('embuddy_nav2_live_executor', enable_rosout=False, start_parameter_services=False)
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)

    mutex = threading.RLock()
    data = {'product': product}
    reference = None
    history = deque(maxlen=30)
    joint_history = deque(maxlen=200)
    nav2_cmd = {'at': 0.0, 'vx': 0.0, 'wz': 0.0}
    quit_ev = threading.Event()
    done_ev = threading.Event()
    command = {'at': 0.0, 'velocity': ZERO, 'ready': False, 'replanning': False}
    SOFT_GATE_REASONS = {
        'source_pair_mismatch', 'fixed_joint_receipt_pair_mismatch', 'localization_invalid',
    }
    SOFT_FAULT_TOLERANCE_SEC = 3.0

    def is_soft_gate_reason(reason_str):
        return bool(reason_str) and (reason_str.startswith('stale_') or reason_str in SOFT_GATE_REASONS)
    feedback_pairs = PoseTransformPairs()
    report = {
        'execute': a.execute,
        'controller': 'nav2',
        'motion_commands': False,
        'product': product,
        'machine_sha256': machine,
        'map_version': bundle['map_version'],
        'goal': a.goal,
        'events': [],
        'outcome': 'PREFLIGHT',
        'nonzero_command_count': 0,
        'peak_command': [0.0, 0.0, 0.0],
    }

    def save(key, **v):
        with mutex:
            now = time.monotonic()
            entry = {'at': now, **v}
            if key == 'joints':
                joint_history.append((now, list(v['position'])))
            elif key == 'pose' and joint_history:
                nearest = min(joint_history, key=lambda row: abs(row[0] - now))
                entry.update(joint_pair_delta_sec=abs(nearest[0] - now), paired_joint_position=nearest[1])
            if key in ('pose', 'transform'):
                m = v['message']
                stamp = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
                pair = feedback_pairs.push(key, stamp, entry)
                if pair:
                    data.update(pair)
            else:
                data[key] = entry

    def on_odom(m):
        q, x = m.pose.pose.orientation, m.pose.pose.position
        vals = [x.x, x.y, x.z, q.x, q.y, q.z, q.w]
        valid = all(math.isfinite(v) for v in vals) and 0.9 < sum(v * v for v in vals[3:]) < 1.1 and m.header.frame_id == 'device0/odom'
        stamp = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
        with mutex:
            old = data.get('odom')
            if old and (stamp <= old['stamp'] or math.dist(vals[:3], old['xyz']) > 0.2):
                valid = False
        save('odom', stamp=stamp, xyz=vals[:3], invalid=not valid)

    def on_nav2_cmd(m):
        with mutex:
            nav2_cmd['at'] = time.monotonic()
            nav2_cmd['vx'] = float(m.linear.x)
            nav2_cmd['wz'] = float(m.angular.z)

    for t, topic, cb in [
        (MotionState, '/motion/motion_state', lambda m: save('motion', state=m.current_motion_task)),
        (JointState, '/hardware/joint_state', lambda m: save('joints', position=list(map(float, m.position)))),
        (JointCommand, '/hardware/joint_command_feedback', lambda m: save('feedback', position=list(map(float, m.position)))),
        (GamepadKeys, '/hardware/gamepad_keys', lambda m: save('gamepad', connected=bool(m.hardware_connected), digital=list(map(int, m.digital_states)), analog=list(map(float, m.analog_states)))),
        (Odometry, '/manifold/ODIN2/device0/odometry', on_odom),
        (PoseStamped, '/embuddy/localization/sensor_pose', lambda m: save('pose', message=m)),
        (TransformStamped, '/embuddy/localization/map_to_odom', lambda m: save('transform', message=m)),
        (PointCloud2, FILTERED_TOPIC, lambda m: save('cloud', message=m)),
        (String, '/embuddy/localization/status', lambda m: save('localization', value=json.loads(m.data))),
    ]:
        node.create_subscription(t, topic, cb, qos)
    node.create_subscription(Twist, '/embuddy/nav2_live/cmd_vel', on_nav2_cmd, 10)

    pub = node.create_publisher(BodyVelCmd, '/motion/body_vel_cmd', qos) if a.execute else None
    status_pub = node.create_publisher(String, '/embuddy/navigation/execution_status', 10)
    tf_pub = node.create_publisher(TFMessage, '/tf', 10)
    odom_pub = node.create_publisher(Odometry, '/embuddy/nav2_live/odom', 10)
    obs_pub = node.create_publisher(PointCloud2, '/embuddy/nav2_live/obstacles', qos)

    def graph():
        competitors = [
            e.node_name
            for topic in ['/motion/body_vel_cmd', '/motion/set_motion_state', '/motion/joint_override_command',
                          '/motion/joint_motion_plan/request', '/gmr/current_retarget_obs', '/gmr/dagger_frame',
                          '/io_teleop/pico_controller_input']
            for e in node.get_publishers_info_by_topic(topic)
            if not (topic == '/motion/body_vel_cmd' and e.node_name == node.get_name())
        ]
        receivers = node.get_subscriptions_info_by_topic('/motion/body_vel_cmd')
        if any(e.node_name != 'locomotion_interface_node' for e in receivers):
            competitors.append('unexpected_subscriber')
        save('graph', competitors=competitors, subscribers=len(receivers))

    node.create_timer(0.1, graph)

    def gate(s, now, moving=False):
        reason = inhibit(s, now, reference, commissioning=moving)
        if reason:
            return reason
        for key in ['pose', 'transform', 'localization']:
            if key not in s or not 0 <= now - s[key]['at'] < 0.35:
                return 'stale_' + key
        if 'cloud' not in s or not 0 <= now - s['cloud']['at'] < 0.55:
            return 'stale_cloud'
        loc = s['localization']['value']
        pose_m, tf_m, cloud_m = s['pose']['message'], s['transform']['message'], s['cloud']['message']
        if not loc.get('valid') or loc.get('state') != 'LOCALIZED':
            return 'localization_invalid'
        if loc.get('map_version') != bundle['map_version'] or loc.get('map_sha256') != bundle['source_pcd_sha256']:
            return 'map_mismatch'
        def stamp(m):
            return m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
        if abs(stamp(pose_m) - stamp(tf_m)) > 150000000 or abs(stamp(cloud_m) - stamp(tf_m)) > 450000000:
            return 'source_pair_mismatch'
        if s['pose'].get('joint_pair_delta_sec', float('inf')) > 0.08:
            return 'fixed_joint_receipt_pair_mismatch'
        return ''

    def publish_nav2_state(pose, linear, angular, map_points):
        stamp = node.get_clock().now().to_msg()
        tf_m = TransformStamped()
        tf_m.header.stamp = stamp
        tf_m.header.frame_id = 'embuddy_nav2/map'
        tf_m.child_frame_id = 'embuddy_nav2/base_link'
        tf_m.transform.translation.x = float(pose[0])
        tf_m.transform.translation.y = float(pose[1])
        tf_m.transform.rotation.z = math.sin(float(pose[2]) / 2.0)
        tf_m.transform.rotation.w = math.cos(float(pose[2]) / 2.0)
        tf_pub.publish(TFMessage(transforms=[tf_m]))

        od = Odometry()
        od.header.stamp = stamp
        od.header.frame_id = 'embuddy_nav2/map'
        od.child_frame_id = 'embuddy_nav2/base_link'
        od.pose.pose.position.x = float(pose[0])
        od.pose.pose.position.y = float(pose[1])
        od.pose.pose.orientation.z = math.sin(float(pose[2]) / 2.0)
        od.pose.pose.orientation.w = math.cos(float(pose[2]) / 2.0)
        od.twist.twist.linear.x = float(linear)
        od.twist.twist.angular.z = float(angular)
        odom_pub.publish(od)

        if len(map_points):
            n = np.asarray(bundle['floor_normal'])
            h = map_points @ n + bundle['floor_offset']
            d2 = (map_points[:, 0] - float(pose[0])) ** 2 + (map_points[:, 1] - float(pose[1])) ** 2
            mask = np.isfinite(map_points).all(1) & (h >= 0.42) & (h < 2.0) & (d2 >= 0.55 ** 2) & (d2 <= 3.0 ** 2)
            sel = map_points[mask]
            sel_h = h[mask]
            if len(sel) >= 5:
                step = max(1, len(sel) // 2500)
                pts = np.column_stack([sel[::step, 0], sel[::step, 1], sel_h[::step]]).astype(np.float32)
                pc = PointCloud2()
                pc.header.stamp = stamp
                pc.header.frame_id = 'embuddy_nav2/map'
                pc.height = 1
                pc.width = len(pts)
                pc.fields = [PointField(name=nm, offset=i * 4, datatype=7, count=1) for i, nm in enumerate(('x', 'y', 'z'))]
                pc.point_step = 12
                pc.row_step = 12 * len(pts)
                pc.is_dense = True
                pc.data = pts.tobytes()
                obs_pub.publish(pc)

    def emit(value):
        if pub:
            m = BodyVelCmd()
            m.header.frame_id = 'body'
            m.header.stamp = node.get_clock().now().to_msg()
            m.linear_velocity = list(value[:2])
            m.yaw_velocity = float(value[2])
            pub.publish(m)
            with mutex:
                report['motion_commands'] = True
                report['nonzero_command_count'] += int(any(abs(v) > 1e-6 for v in value))
                report['peak_command'] = [max(old, abs(v)) for old, v in zip(report['peak_command'], value)]

    old_sigs = {sig: signal.signal(sig, lambda *_: quit_ev.set()) for sig in (signal.SIGINT, signal.SIGTERM)}

    def writer():
        started = False
        previous = time.monotonic()
        soft_fault_since = None
        while not done_ev.is_set() and not quit_ev.is_set():
            now = time.monotonic()
            with mutex:
                s = dict(data)
                c = dict(command)
            if c['ready']:
                reason = gate(s, now, True)
                deadline_hit = (not c.get('replanning')) and (now - c['at'] > 0.35 or now - previous > 0.12)
                if is_soft_gate_reason(reason) and not deadline_hit:
                    # 瞬时感知抖动：立即发零速原地稳住，容忍 3.0s 内自动恢复，绝不因单帧卡顿终止导览
                    if soft_fault_since is None:
                        soft_fault_since = now
                    if now - soft_fault_since <= SOFT_FAULT_TOLERANCE_SEC:
                        emit(ZERO)
                        started = True
                        previous = now
                        quit_ev.wait(0.01)
                        continue
                else:
                    soft_fault_since = None
                if reason or deadline_hit:
                    with mutex:
                        report.update(outcome='ABORTED', reason=reason or 'writer_or_controller_deadline')
                    quit_ev.set()
                    emit(ZERO)
                    break
                emit(ZERO if c.get('replanning') else c['velocity'])
                started = True
            else:
                soft_fault_since = None
            previous = now
            quit_ev.wait(0.01)
        if started:
            for _ in range(250):
                emit(ZERO)
                with mutex:
                    pad = data.get('gamepad', {})
                if any(pad.get('digital', [])) or any(abs(v) > 0.08 for v in pad.get('analog', [])):
                    break
                time.sleep(0.01)

    def current_body_pose(s):
        m = s['pose']['message']
        p0, q = m.pose.position, m.pose.orientation
        mat = pose_matrix([p0.x, p0.y, p0.z], [q.x, q.y, q.z, q.w]) @ np.linalg.inv(base_to_imu(chain, s['pose']['paired_joint_position']))
        pose = [float(mat[0, 3]), float(mat[1, 3]), float(Rotation.from_matrix(mat[:3, :3]).as_euler('xyz')[2])]
        stamp = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
        t = s['transform']['message'].transform
        trans = pose_matrix([t.translation.x, t.translation.y, t.translation.z], [t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w])
        return pose, stamp, trans, float(mat[2, 3])

    last_tf_pub = [0.0]

    def pump_nav2():
        rclpy.spin_once(node, timeout_sec=0.02)
        now = time.monotonic()
        with mutex:
            if command.get('replanning'):
                command['at'] = now
        if now - last_tf_pub[0] < 0.05:
            return
        with mutex:
            s = dict(data)
        if 'pose' in s and 'transform' in s and 'paired_joint_position' in s['pose']:
            try:
                p_cur, _, tr_cur, _ = current_body_pose(s)
                pts_cur = transform_points(xyz_view(s['cloud']['message']), tr_cur) if 'cloud' in s else np.empty((0, 3))
                publish_nav2_state(p_cur, 0.0, 0.0, pts_cur)
                last_tf_pub[0] = now
            except Exception:
                pass

    tour_cfg = load_nav2_tour_config(root / 'config/nav2_tour_params.yaml')
    speech_cfg = tour_cfg['speech']
    adapter_cfg = tour_cfg['adapter']
    nav2_work = a.output.parent / ('nav2_work_' + a.output.stem)
    nav2 = LiveNav2Stack(node, pump_nav2, a.map / 'map.yaml', nav2_work, tour_cfg=tour_cfg)
    writer_thread = threading.Thread(target=writer, daemon=True)
    writer_thread.start()

    try:
        # 1. Preflight wait for healthy localization + sensors (fast 0.3s settle)
        preflight_end = time.monotonic() + 15.0
        ready_at = None
        while not quit_ev.is_set():
            rclpy.spin_once(node, timeout_sec=0.02)
            now = time.monotonic()
            with mutex:
                s = dict(data)
            reason = gate(s, now, False)
            if reason:
                ready_at = None
                if now > preflight_end:
                    with mutex:
                        report.update(outcome='REFUSED', reason=reason)
                    raise SystemExit(1)
                continue
            if ready_at is None:
                ready_at = now
                reference = {k: list(s[k]['position']) for k in ('joints', 'feedback')}
            if now - ready_at >= 0.3:
                break

        # Compute initial body pose and start Nav2 (parallel node launch)
        with mutex:
            s = dict(data)
        pose, stamp, trans, z_val = current_body_pose(s)
        pts = transform_points(xyz_view(s['cloud']['message']), trans)
        publish_nav2_state(pose, 0.0, 0.0, pts)

        nav2.start()
        # Brief 2-frame sync (pump_nav2 already streamed TF at 20Hz during start)
        for _ in range(2):
            rclpy.spin_once(node, timeout_sec=0.04)
            with mutex:
                s = dict(data)
            pose, stamp, trans, z_val = current_body_pose(s)
            publish_nav2_state(pose, 0.0, 0.0, transform_points(xyz_view(s['cloud']['message']), trans))

        # Build waypoint list (single goal or multi-stop --route-request)
        if a.route_request and a.route_request.is_file():
            route_req = json.loads(a.route_request.read_text())
            waypoints = list(route_req.get('points') or [])
            if not waypoints:
                raise RuntimeError('Empty route request')
        else:
            waypoints = [{'id': 1, 'name': 'goal', 'x': a.goal[0], 'y': a.goal[1], 'yaw': a.goal[2]}]

        results = []
        arrival_events = []
        last_progress_write = [0.0]

        def write_progress(target_idx, state_name, reason_text='', force=False):
            if not a.progress_output:
                return
            now_p = time.monotonic()
            if not force and now_p - last_progress_write[0] < 0.40:
                return
            last_progress_write[0] = now_p
            with mutex:
                mc = bool(report['motion_commands'])
            payload_p = {
                'target_index': target_idx,
                'state': state_name,
                'reason': reason_text,
                'results': results,
                'arrival_events': arrival_events,
                'recovery_events': [],
                'motion_commands': mc,
            }
            tmp = a.progress_output.with_suffix('.tmp')
            tmp.write_text(json.dumps(payload_p, ensure_ascii=False))
            tmp.replace(a.progress_output)

        def perform_station_script(point, target_idx):
            nonlocal reference
            speech = str(point.get('speech_text', '') or '').strip()
            gesture = str(point.get('gesture', '') or '').strip()
            if not speech and not gesture:
                return
            script = root / 'scripts/tour_guide_gestures.py'
            if not script.is_file():
                return
            # Pause BodyVelCmd writer while performing upper-body gesture & speech
            with mutex:
                command.update(at=time.monotonic(), velocity=ZERO, ready=False)
            if pub:
                for _ in range(5):
                    emit(ZERO)
                    time.sleep(0.01)
            st_name = point.get('name', str(point.get('id', target_idx)))
            write_progress(target_idx, 'PERFORMING', f'站点「{st_name}」正在执行讲解与动作', force=True)
            cmd = ['python3', '-u', str(script), '--action', gesture or 'none', '--loops', '1', '--no-announce']
            if speech:
                cmd += ['--speech', speech]
            uid = os.getuid()
            env = dict(os.environ)
            env.setdefault('XDG_RUNTIME_DIR', f'/run/user/{uid}')
            env.setdefault('PULSE_SERVER', f'unix:/run/user/{uid}/pulse/native')
            shell_cmd = 'source /opt/ros/humble/setup.bash && source /app/applications/install/setup.bash && exec ' + ' '.join(
                "'" + arg.replace("'", "'\"'\"'") + "'" for arg in cmd
            )
            log_path = a.output.parent / f"station_{point.get('id', target_idx)}_perform.log"
            with log_path.open('w') as log:
                proc = subprocess.Popen(
                    ['bash', '-lc', shell_cmd], cwd=root, env=env,
                    stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                )
                p_deadline = time.monotonic() + 90.0
                while proc.poll() is None:
                    pump_nav2()
                    if quit_ev.is_set() or time.monotonic() > p_deadline:
                        if proc.poll() is None:
                            try:
                                os.killpg(proc.pid, signal.SIGINT)
                                proc.wait(timeout=8)
                            except Exception:
                                try:
                                    os.killpg(proc.pid, signal.SIGTERM)
                                except Exception:
                                    pass
                        break
            # Ensure robot returned to rl_basic even if gesture subprocess exited abnormally
            with mutex:
                cur_mode = (data.get('motion') or {}).get('state')
            if cur_mode != 'rl_basic' and not quit_ev.is_set():
                try:
                    req_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
                    mode_pub = node.create_publisher(MotionStateRequest, '/motion/set_motion_state', req_qos)
                    mreq = MotionStateRequest()
                    mreq.target_motion_name = 'rl_basic'
                    mode_pub.publish(mreq)
                    wait_end = time.monotonic() + 3.0
                    while time.monotonic() < wait_end and not quit_ev.is_set():
                        pump_nav2()
                        with mutex:
                            if (data.get('motion') or {}).get('state') == 'rl_basic':
                                break
                    node.destroy_publisher(mode_pub)
                except Exception:
                    pass
            # Wait just until DDS publisher clears (typically ~0.2s) and refresh joint reference
            settle_start = time.monotonic()
            settle_end = settle_start + 0.8
            while time.monotonic() < settle_end and not quit_ev.is_set():
                pump_nav2()
                if time.monotonic() - settle_start >= 0.2 and not graph():
                    break
            with mutex:
                s_ref = dict(data)
            if 'joints' in s_ref and 'feedback' in s_ref:
                reference = {k: list(s_ref[k]['position']) for k in ('joints', 'feedback')}
            history.clear()

        blocked_prompt_text = str(speech_cfg.get('blocked_prompt', '') or '').strip()
        blocked_after_sec = float(speech_cfg.get('blocked_prompt_after_sec', 3.5))
        blocked_cooldown_sec = float(speech_cfg.get('blocked_prompt_cooldown_sec', 8.0))
        tts_voice = str(speech_cfg.get('voice', 'Ethan') or 'Ethan')
        last_blocked_prompt_at = [0.0]
        blocked_prompt_busy = [False]

        def prewarm_tts_async():
            try:
                speeches = [str(p.get('speech_text', '') or '').strip() for p in waypoints]
                speeches = [s for s in speeches if s]
                if blocked_prompt_text:
                    speeches.append(blocked_prompt_text)
                if not speeches:
                    return
                import tour_guide_gestures as tgg
                spk = tgg.VoiceSpeaker(voice=tts_voice, enabled=True)
                for txt in speeches:
                    if quit_ev.is_set():
                        break
                    spk.prepare(txt)
            except Exception:
                pass

        def maybe_speak_blocked_prompt(blocked_since):
            if not a.execute or not blocked_prompt_text or blocked_prompt_busy[0]:
                return
            now_b = time.monotonic()
            if now_b - blocked_since < blocked_after_sec:
                return
            if now_b - last_blocked_prompt_at[0] < blocked_cooldown_sec:
                return
            last_blocked_prompt_at[0] = now_b
            blocked_prompt_busy[0] = True

            def _worker():
                try:
                    import tour_guide_gestures as tgg
                    spk = tgg.VoiceSpeaker(voice=tts_voice, enabled=True)
                    spk.speak(blocked_prompt_text)
                except Exception:
                    pass
                finally:
                    blocked_prompt_busy[0] = False

            threading.Thread(target=_worker, daemon=True).start()

        if a.execute:
            threading.Thread(target=prewarm_tts_async, daemon=True).start()

        def plan_with_retry(goal_pose, deadline_t, st_idx, st_name):
            """规划路径；若面前暂时有行人挡路则自动清除残影并周期重规划绕行，不轻易中止导览"""
            last_try = 0.0
            blocked_since = None
            fail_streak = 0
            while not quit_ev.is_set() and time.monotonic() < deadline_t:
                pump_nav2()
                now_t = time.monotonic()
                if now_t - last_try < 0.6:
                    continue
                last_try = now_t
                with mutex:
                    s_cur = dict(data)
                p_cur, _, tr_cur, _ = current_body_pose(s_cur)
                publish_nav2_state(p_cur, 0.0, 0.0, transform_points(xyz_view(s_cur['cloud']['message']), tr_cur))
                try:
                    return nav2.plan(p_cur, goal_pose)
                except Exception:
                    fail_streak += 1
                    if blocked_since is None:
                        blocked_since = now_t
                    if fail_streak % 2 == 0:
                        nav2.clear_costmaps()
                    maybe_speak_blocked_prompt(blocked_since)
                    write_progress(st_idx, 'WAITING_PERSON', f'站点「{st_name}」前方有行人，正在自动绕行或等待让路')
            return None

        # Plan first waypoint to verify connectivity (dry-run fails fast; live retries past people)
        first_goal = [float(waypoints[0]['x']), float(waypoints[0]['y']), float(waypoints[0]['yaw'])]
        if not a.execute:
            path = nav2.plan(pose, first_goal)
            path_xy = [[p.pose.position.x, p.pose.position.y] for p in path.poses]
            with mutex:
                report['planned_path'] = path_xy
                report.update(outcome='TRIAL_READY', reason='Nav2 SmacPlanner2D path verified (dry run)')
            return 0

        # 2. Persistent Nav2 multi-stop loop (zero Nav2 restart between stations)
        with mutex:
            report['outcome'] = 'RUNNING'
            report['results'] = results
            report['arrival_events'] = arrival_events

        all_succeeded = True
        for st_idx, point in enumerate(waypoints, 1):
            if quit_ev.is_set():
                all_succeeded = False
                break
            goal = [float(point['x']), float(point['y']), float(point['yaw'])]
            st_name = point.get('name', str(point.get('id', st_idx)))
            write_progress(st_idx, 'NAV2_FOLLOWING', f'正在前往站点「{st_name}」', force=True)

            run_deadline = time.monotonic() + a.seconds
            path = plan_with_retry(goal, run_deadline, st_idx, st_name)
            if path is None:
                leg_outcome = 'CANCELLED' if quit_ev.is_set() else 'STOPPED'
                leg_reason = 'Cancelled' if quit_ev.is_set() else 'Nav2 plan timeout (blocked)'
                results.append({'index': st_idx, 'point_id': point.get('id', st_idx), 'outcome': leg_outcome, 'reason': leg_reason})
                with mutex:
                    report.update(outcome=leg_outcome, reason=leg_reason)
                all_succeeded = False
                break

            path_xy = [[p.pose.position.x, p.pose.position.y] for p in path.poses]
            with mutex:
                report['planned_path'] = path_xy

            nav2.start_follow(path)
            turn_ctrl = PredictiveTurn(revalidate_progress=True)
            phase = 'NAV2_FOLLOWING'
            rest_at = None
            last_replan_at = 0.0
            replan_fail_streak = 0
            blocked_since = None
            soft_fault_since = None
            max_deadline = run_deadline + 180.0
            last_tick = time.monotonic()
            leg_outcome = 'RUNNING'
            leg_reason = ''
            leg_error = {'position_m': float('inf'), 'heading_rad': 0.0}

            while not quit_ev.is_set() and time.monotonic() < run_deadline:
                rclpy.spin_once(node, timeout_sec=0.02)
                now = time.monotonic()
                if now - last_tick < 0.08:
                    continue
                tick_dt = now - last_tick
                last_tick = now
                with mutex:
                    s = dict(data)
                    nc = dict(nav2_cmd)
                reason = gate(s, now, True)
                if reason:
                    if is_soft_gate_reason(reason):
                        if soft_fault_since is None:
                            soft_fault_since = now
                        if now - soft_fault_since <= SOFT_FAULT_TOLERANCE_SEC:
                            with mutex:
                                command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=False)
                            continue
                    leg_outcome = 'ABORTED'
                    leg_reason = reason
                    with mutex:
                        report.update(outcome='ABORTED', reason=reason)
                    break
                soft_fault_since = None
                pose, stamp, trans, z_val = current_body_pose(s)
                if history:
                    fault, _ = pose_step_fault(history[-1][1], pose, history[-1][2], stamp, history[-1][3], trans, z_val)
                    if fault:
                        leg_outcome = 'ABORTED'
                        leg_reason = fault
                        with mutex:
                            report.update(outcome='ABORTED', reason=fault)
                        break
                    prior = min(history, key=lambda row: abs(row[0] - (now - 0.6)))
                    dt = max(0.05, now - prior[0])
                    linear = math.dist(pose[:2], prior[1][:2]) / dt
                    angular = wrap_angle(pose[2] - prior[1][2]) / dt
                else:
                    linear = angular = 0.0
                history.append((now, pose, stamp, trans.copy()))
                pts = transform_points(xyz_view(s['cloud']['message']), trans)
                publish_nav2_state(pose, linear, angular, pts)

                dist = math.dist(pose[:2], goal[:2])
                yaw_err = wrap_angle(goal[2] - pose[2])
                leg_error = {'position_m': dist, 'heading_rad': yaw_err}

                if phase == 'NAV2_FOLLOWING':
                    if dist <= a.position_tolerance:
                        with mutex:
                            command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=True)
                        nav2.cancel_follow()
                        with mutex:
                            command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=False)
                        phase = 'ALIGNING' if abs(yaw_err) > a.heading_tolerance else 'SETTLING'
                        turn_ctrl.reset()
                        rest_at = None
                        cmd_vel = ZERO
                    elif now - nc['at'] <= 0.6:
                        blocked_since = None
                        replan_fail_streak = 0
                        cmd_vel = adapt_nav2_cmd(nc['vx'], nc['wz'], dist, linear, adapter_cfg=adapter_cfg)
                    else:
                        # Person or dynamic obstacle paused RPP -> continuously replan around them instead of aborting
                        cmd_vel = ZERO
                        if blocked_since is None:
                            blocked_since = now
                        # Pause leg countdown while politely waiting for a moving person (capped by max_deadline)
                        run_deadline = min(max_deadline, run_deadline + tick_dt)
                        maybe_speak_blocked_prompt(blocked_since)
                        if now - last_replan_at >= 0.8:
                            last_replan_at = now
                            with mutex:
                                command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=True)
                            try:
                                if replan_fail_streak >= 2:
                                    nav2.clear_costmaps()
                                path = nav2.plan(pose, goal)
                                path_xy = [[p.pose.position.x, p.pose.position.y] for p in path.poses]
                                nav2.start_follow(path)
                                replan_fail_streak = 0
                            except Exception:
                                replan_fail_streak += 1
                                write_progress(st_idx, 'WAITING_PERSON', f'前方有行人，等待让路或绕行前往「{st_name}」')
                            finally:
                                with mutex:
                                    command.update(at=time.monotonic(), velocity=ZERO, ready=True, replanning=False)
                elif phase == 'ALIGNING':
                    if abs(yaw_err) <= a.heading_tolerance and abs(angular) < 0.05:
                        phase = 'SETTLING'
                        rest_at = None
                        cmd_vel = ZERO
                    else:
                        wz = turn_ctrl.update(now, yaw_err, angular, a.heading_tolerance)
                        cmd_vel = (0.0, 0.0, wz)
                else:  # SETTLING
                    cmd_vel = ZERO
                    has_script = bool((point.get('speech_text') or '').strip() or (point.get('gesture') or '').strip())
                    effective_hold = min(a.hold_sec, 0.35) if has_script else min(a.hold_sec, 0.8)
                    if abs(linear) < 0.06 and abs(angular) < 0.08:
                        if rest_at is None:
                            rest_at = now
                        elif now - rest_at >= effective_hold:
                            leg_outcome = 'SUCCEEDED'
                            leg_reason = 'Nav2 goal reached and settled'
                            break
                    else:
                        rest_at = None

                with mutex:
                    command.update(at=time.monotonic(), velocity=cmd_vel, ready=True)
                    report['final_error'] = leg_error

                ev = {
                    'state': phase,
                    'reason': '',
                    'pose': pose,
                    'body_pose': pose,
                    'distance': dist,
                    'command': list(cmd_vel),
                    'nav2_cmd': [nc['vx'], nc['wz']],
                    'at': now,
                    'goal_error': leg_error,
                    'measured_linear': linear,
                    'measured_angular': angular,
                    'mission_id': os.environ.get('EMBUDDY_MISSION_ID'),
                    'execute': a.execute,
                    'map_version': bundle['map_version'],
                    'target_index': st_idx,
                    'target_name': st_name,
                    'path': path_xy[::max(1, len(path_xy) // 100)],
                }
                status_pub.publish(String(data=json.dumps(ev)))
                write_progress(st_idx, phase, f'正在前往站点「{st_name}」')
                with mutex:
                    if not report['events'] or now - report['events'][-1]['at'] >= 0.20:
                        ev_log = {k: v for k, v in ev.items() if k != 'path'}
                        report['events'].append(ev_log)

            nav2.cancel_follow()
            if leg_outcome == 'RUNNING' and time.monotonic() >= run_deadline:
                leg_outcome = 'STOPPED'
                leg_reason = 'Nav2 mission timeout'
                with mutex:
                    report.update(outcome='STOPPED', reason=leg_reason)

            results.append({
                'index': st_idx,
                'point_id': point.get('id', st_idx),
                'outcome': leg_outcome,
                'final_error': leg_error,
                'reason': leg_reason,
            })

            if leg_outcome != 'SUCCEEDED':
                all_succeeded = False
                write_progress(st_idx, leg_outcome, leg_reason, force=True)
                break

            arrival_events.append({
                'point_id': point.get('id', st_idx),
                'index': st_idx,
                'at': time.time(),
                'type': 'ARRIVED_AND_STOPPED',
                'final_error': leg_error,
            })
            write_progress(st_idx, 'ARRIVED', f'站点「{st_name}」已到达并停稳', force=True)

            if a.execute and not quit_ev.is_set() and not a.skip_script:
                perform_station_script(point, st_idx)

        if all_succeeded and not quit_ev.is_set():
            with mutex:
                report.update(
                    outcome='SUCCEEDED',
                    reason='Nav2 全部站点已到达并完成讲解' if any((p.get('speech_text') or p.get('gesture')) for p in waypoints) else 'Nav2 goal reached and settled',
                    results=results,
                    arrival_events=arrival_events,
                )
            write_progress(len(waypoints), 'SUCCEEDED', report['reason'], force=True)
    except SystemExit:
        pass
    except Exception as exc:
        with mutex:
            report.update(outcome='ERROR', reason=repr(exc))
    finally:
        quit_ev.set()
        with mutex:
            command.update(at=time.monotonic(), velocity=ZERO, ready=False)
        done_ev.set()
        writer_thread.join(timeout=5.0)
        nav2.cancel_follow()
        nav2.close()
        node.destroy_node()
        rclpy.shutdown()
        lockfile.close()
        for sig, hdl in old_sigs.items():
            signal.signal(sig, hdl)
        a.output.parent.mkdir(parents=True, exist_ok=True)
        a.output.write_text(json.dumps(report, indent=2))
    print(json.dumps({k: v for k, v in report.items() if k not in ('events', 'planned_path')}), flush=True)
    return 0 if report['outcome'] in ('SUCCEEDED', 'TRIAL_READY') else 1


if __name__ == '__main__':
    raise SystemExit(main())
