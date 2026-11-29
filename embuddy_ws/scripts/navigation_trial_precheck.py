"""Read-only next-trial report, without claiming physical navigation readiness."""
import argparse,json,os,time,urllib.request
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from interface_protocol.msg import MotionState,JointState,GamepadKeys
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--seconds',type=float,default=4);parser.add_argument('--output',type=Path);a=parser.parse_args()
    if not 2<=a.seconds<=10:parser.error('Observation window must be 2..10s')
    rclpy.init();node=Node('embuddy_readonly_trial_precheck',enable_rosout=False,start_parameter_services=False);data={};counts={}
    def receive(key,msg):data[key]=(time.monotonic(),msg);counts[key]=counts.get(key,0)+1
    topics=[('motion',MotionState,'/motion/motion_state'),('joints',JointState,'/hardware/joint_state'),
        ('pad',GamepadKeys,'/hardware/gamepad_keys'),('odom',Odometry,'/manifold/ODIN2/device0/odometry'),
        ('cloud',PointCloud2,'/embuddy/perception/cloud/filtered')]
    subs=[node.create_subscription(kind,topic,lambda m,key=key:receive(key,m),qos_profile_sensor_data) for key,kind,topic in topics]
    end=time.monotonic()+a.seconds
    try:
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.02)
        now=time.monotonic();blockers=[]
        for key in ('motion','joints','pad','odom','cloud'):
            if key not in data or now-data[key][0]>.4:blockers.append('missing_or_stale_'+key)
        state=data['motion'][1].current_motion_task if 'motion' in data else None
        if state!='rl_basic':blockers.append('walking_mode_not_ready')
        if 'joints' in data:
            count=len(data['joints'][1].position)
            if count!=(43 if os.environ.get('PRODUCT')=='t800pro' else 25):blockers.append('joint_layout_mismatch')
        else:count=None
        if 'pad' in data:
            pad=data['pad'][1]
            if not pad.hardware_connected or any(pad.digital_states) or any(abs(v)>.08 for v in pad.analog_states):blockers.append('handpad_not_ready')
        try:
            console=json.load(urllib.request.urlopen('http://127.0.0.1:8088/api/state',timeout=3))
            if not console.get('localized'):blockers.append('map_localization_not_ready')
            if (console.get('navigation') or {}).get('active'):blockers.append('navigation_already_active')
        except OSError:blockers.append('workstation_unavailable');console={}
        publishers=[e.node_name for e in node.get_publishers_info_by_topic('/motion/body_vel_cmd')]
        if publishers:blockers.append('velocity_publisher_present')
        blockers.extend(['new_robot_response_and_stop_model_unverified','physical_writer_integration_not_released','site_readiness_required_before_motion'])
        report={'scope':'Read-only precheck, never enables motion','motion_commands':False,'physical_navigation_ready':False,
            'motion_mode':state,'joint_count':count,'received_counts':counts,'receipt_ages':{k:now-v[0] for k,v in data.items()},
            'selected_map':console.get('selected'),'localized':console.get('localized'),
            'velocity_publishers':publishers,'blockers':blockers,'next_step':'Restore native walking mode before attended response measurements; software isolation may continue'}
        if a.output:
            a.output.parent.mkdir(parents=True,exist_ok=True)
            with a.output.open('x') as f:json.dump(report,f,ensure_ascii=False,indent=2)
        print(json.dumps(report,ensure_ascii=False))
    finally:node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
