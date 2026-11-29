"""Inspect workstation and optional Nav2 dependencies; never starts robot nodes."""
import argparse,hashlib,importlib.util,json,os
from pathlib import Path


def inspect(root):
    packages={}
    try:
        from ament_index_python.packages import get_package_prefix,PackageNotFoundError
        for name in ('nav2_map_server','nav2_planner','nav2_controller','nav2_smac_planner',
                     'nav2_regulated_pure_pursuit_controller','nav2_bt_navigator','nav2_behaviors','nav2_msgs','tf2_ros'):
            try:packages[name]={'installed':True,'prefix':get_package_prefix(name)}
            except PackageNotFoundError:packages[name]={'installed':False}
    except ImportError:packages={'ament_index_python':{'installed':False}}
    def load(name):
        try:return json.loads((root/name).read_text())
        except (OSError,ValueError):return None
    live=load('config/live_navigation.json');obstacles=load('config/navigation_obstacles.json')
    serial=Path('/sys/firmware/devicetree/base/serial-number')
    dependencies={name:importlib.util.find_spec(name) is not None for name in ('numpy','scipy','yaml','PIL','rclpy')}
    return {'scope':'Preparation only; no graph mutations or motion commands','physical_navigation_ready':False,
        'motion_commands':False,'product':os.environ.get('PRODUCT'),'ros_domain':os.environ.get('ROS_DOMAIN_ID'),
        'navigation_disabled':live is not None and live.get('enabled') is False,
        'low_obstacle_ignore_disabled':obstacles is not None and obstacles.get('ignore_low_obstacles') is False,
        'python_dependencies':dependencies,'nav2_packages':packages,
        'missing_nav2_packages':[name for name,value in packages.items() if not value['installed']],
        'soc_serial_sha256':hashlib.sha256(serial.read_bytes()).hexdigest() if serial.exists() else None,
        'identity_note':'Cloned machine-id/SSH key cannot establish robot calibration identity; SoC identity alone does not bind gait or chassis.',
        'pending_physical_evidence':['joint_feedback_matches_real_pose','sensor_to_body_extrinsics_and_clock_pairing',
          'signed_motion_velocity','forward_and_both_turn_responses','combined_turn_response','zero_command_stop_distribution',
          'manual_takeover','held_out_stopping_envelope','repeatable_stopped_goal_accuracy'],
        'preparation_implementations':{'isolated_cpp_writer_source':(root/'src/embuddy_command_writer/src/command_writer.cpp').is_file(),
          'isolated_writer_physical_output_implemented':False,
          'stopped_station_supervisor':(root/'scripts/tour_session.py').is_file(),
          'response_model_contract':(root/'scripts/motion_response_model.py').is_file(),
          'nav2_isolated_runtime':(root/'scripts/nav2_isolated_runtime.py').is_file(),
          'private_nav2_environment_available':Path('/home/ubuntu/embuddy_nav2_overlay/env.sh').is_file()},
        'remaining_implementation':['T800 validated command response adapter','production integration of independent command publisher and lease watchdog',
          'live Nav2 input integration and collision/stop-model checks','obstacle wait/replan and stopped-goal checker']}


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,default=Path(__file__).resolve().parents[1]);p.add_argument('--output',type=Path);a=p.parse_args()
    value=inspect(a.root)
    if a.output:
        a.output.parent.mkdir(parents=True,exist_ok=True)
        with a.output.open('x',encoding='utf-8') as f:json.dump(value,f,ensure_ascii=False,indent=2)
    print(json.dumps(value,ensure_ascii=False))


if __name__=='__main__':main()
