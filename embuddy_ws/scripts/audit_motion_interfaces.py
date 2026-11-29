"""Observe deployed motion interfaces. No command publishers or service clients.

Run on the Orin after sourcing its factory ROS environment. Head/waist array
indices are reference-model hypotheses, not certified hardware mappings.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import time


TOPICS = [
    '/motion/body_vel_cmd', '/motion/body_locomotion_cmd',
    '/motion/motion_state', '/motion/set_motion_state',
    '/motion/joint_override_command', '/motion/joint_motion_plan/request',
    '/motion/joint_motion_plan/state', '/hardware/joint_state',
    '/hardware/joint_command_feedback', '/hardware/gamepad_keys',
]


def endpoint(info):
    q = info.qos_profile
    return dict(node=info.node_name, namespace=info.node_namespace,
                type=info.topic_type, qos=dict(
                    reliability=str(q.reliability), durability=str(q.durability),
                    history=str(q.history), depth=q.depth))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--seconds', type=float, default=12.)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    if not 1 <= args.seconds <= 60:
        p.error('--seconds must be between 1 and 60')
    if args.output.exists():
        p.error('refusing to overwrite existing evidence')
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from rclpy.utilities import remove_ros_args
    from rosidl_runtime_py.utilities import get_message
    from rosidl_runtime_py.convert import message_to_ordereddict

    rclpy.init(args=remove_ros_args(args=[]))
    node = rclpy.create_node('embuddy_motion_readonly_audit',
                            enable_rosout=False, start_parameter_services=False)
    report = dict(scope='read-only ROS graph and subscription observation',
                  motion_commands=False, schema_version=1,
                  started_unix=time.time(), ros_domain=os.getenv('ROS_DOMAIN_ID'),
                  reference_indices={'waist_yaw': 12, 'head_pitch': 23, 'head_yaw': 24},
                  hardware_index_mapping_verified=False,
                  unknown=['velocity limits', 'watchdog behavior', 'controller arbitration',
                           'stop distance', 'gait head/waist holding behavior'],
                  topics={}, definitions={}, errors=[])
    streams = {}
    subscriptions = {}

    def receive(topic, msg):
        t = time.monotonic()
        d = streams[topic]
        d['count'] += 1
        d['last_rx'] = t
        if d['first_rx'] is None:
            d['first_rx'] = t
        value = message_to_ordereddict(msg)
        if d['count'] == 1:
            d['first'] = value
        d['last'] = value
        if hasattr(msg, 'current_motion_task'):
            name = msg.current_motion_task
            d.setdefault('observed_states', {})[name] = d.get('observed_states', {}).get(name, 0) + 1
        if hasattr(msg, 'header'):
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if 'previous_stamp' in d and stamp <= d['previous_stamp']:
                d['nonincreasing_stamps'] = d.get('nonincreasing_stamps', 0) + 1
            d['previous_stamp'] = stamp
            d['last_receive_ros_minus_header_sec'] = node.get_clock().now().nanoseconds * 1e-9 - stamp
        if topic == '/hardware/joint_state':
            d.setdefault('position_lengths', {})[str(len(msg.position))] = True
            for index in [12, 23, 24]:
                if len(msg.position) <= index:
                    continue
                value = float(msg.position[index])
                if not math.isfinite(value):
                    d['nonfinite_reference_positions'] = d.get('nonfinite_reference_positions', 0) + 1
                    continue
                joint = d.setdefault('reference_position_ranges_rad', {}).setdefault(
                    str(index), {'min': value, 'max': value})
                joint['min'] = min(joint['min'], value)
                joint['max'] = max(joint['max'], value)

    qos = QoSProfile(depth=3, reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)
    begin = time.monotonic()
    try:
        while time.monotonic() - begin < args.seconds:
            graph = dict(node.get_topic_names_and_types())
            for topic in TOPICS:
                if topic in subscriptions or topic not in graph:
                    continue
                types = graph[topic]
                if len(types) != 1:
                    report['errors'].append({'topic': topic, 'types': types})
                    subscriptions[topic] = None
                    continue
                try:
                    msg_type = get_message(types[0])
                    streams[topic] = dict(count=0, first_rx=None, last_rx=None)
                    subscriptions[topic] = node.create_subscription(
                        msg_type, topic, lambda msg, name=topic: receive(name, msg), qos)
                except Exception as exc:
                    report['errors'].append({'topic': topic, 'error': str(exc)})
                    subscriptions[topic] = None
            rclpy.spin_once(node, timeout_sec=.02)
        ended = time.monotonic()
        graph = dict(node.get_topic_names_and_types())
        for topic in TOPICS:
            data = streams.get(topic, dict(count=0))
            if data['count'] > 1:
                data['observed_callback_hz'] = (data['count'] - 1) / (data['last_rx'] - data['first_rx'])
            if data.get('last_rx') is not None:
                data['last_receive_age_sec'] = ended - data['last_rx']
            report['topics'][topic] = dict(types=graph.get(topic, []),
                publishers=[endpoint(e) for e in node.get_publishers_info_by_topic(topic)],
                subscribers=[endpoint(e) for e in node.get_subscriptions_info_by_topic(topic)
                             if e.node_name != node.get_name()], observation=data)
        report['observation_elapsed_sec'] = ended - begin
        types = {t for entry in report['topics'].values() for t in entry['types']}
        for name in sorted(types):
            result = subprocess.run(['ros2', 'interface', 'show', name],
                                    capture_output=True, text=True, timeout=10)
            report['definitions'][name] = dict(returncode=result.returncode,
                text=result.stdout, error=result.stderr,
                sha256=hashlib.sha256(result.stdout.encode()).hexdigest())
    finally:
        node.destroy_node()
        rclpy.shutdown()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('x', encoding='utf-8') as stream:
        json.dump(report, stream, indent=2, ensure_ascii=False, allow_nan=False)
    print(json.dumps({'output': str(args.output), 'motion_commands': False,
                      'topics': {k: v['observation']['count'] for k, v in report['topics'].items()},
                      'errors': report['errors']}, ensure_ascii=False))


if __name__ == '__main__':
    main()
