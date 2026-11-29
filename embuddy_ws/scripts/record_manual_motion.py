"""Read-only manual-control baseline recorder; no publishers or service clients.

Run on Nezha with its installed interface_protocol (including monitor messages).
Creates JSONL rows with both receipt clocks and original source header. Cross-
device receipt offsets are observations, not clock synchronization.
"""
import argparse,json,math,os,signal,time
from pathlib import Path


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--seconds',type=float,default=600.)
    a=p.parse_args()
    if not 10<=a.seconds<=900:p.error('Duration must be 10..900 seconds')
    if a.output.exists():p.error('Output must be a new directory')
    a.output.mkdir(parents=True)
    import rclpy
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import qos_profile_sensor_data
    from interface_protocol.msg import BodyVelCmd,DynamicVectorDouble,GamepadKeys,JointState,JointCommand,MotionState
    from nav_msgs.msg import Odometry
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    node=Node('embuddy_manual_baseline_recorder',enable_rosout=False,start_parameter_services=False)
    rows=(a.output/'samples.jsonl').open('x',encoding='utf-8')
    started=time.monotonic();stop=False;last={};counts={};received={};latest={};limits={};issues={}
    old={}
    def request_stop(*_):
        nonlocal stop
        stop=True
    for sig in [signal.SIGINT,signal.SIGTERM]:old[sig]=signal.signal(sig,request_stop)
    def receive(key,m):
        now=time.monotonic();received[key]=received.get(key,0)+1
        # Preserve 50Hz handpad and 10Hz Odin; monitors100Hz, joints50Hz suffice.
        interval=.02 if key in ['joints','joint_targets'] else .009 if key in ['remote_command','policy_command'] else 0.
        if now-last.get(key,-1e9)<interval:return
        last[key]=now
        if key=='mode':value={'state':m.current_motion_task,'available':list(m.available_transition_motions)}
        elif key=='gamepad':value={'connected':bool(m.hardware_connected),'digital':list(map(int,m.digital_states)),'analog':list(map(float,m.analog_states))}
        elif key in ['joints','joint_targets']:
            value={'position':list(map(float,m.position)),'velocity':list(map(float,m.velocity))}
        elif key=='odom':
            p,q=m.pose.pose.position,m.pose.pose.orientation
            value={'xyz':[float(p.x),float(p.y),float(p.z)],'quaternion':[float(q.x),float(q.y),float(q.z),float(q.w)],
                   'yaw':math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))}
        elif key=='ros_command':value={'linear':list(map(float,m.linear_velocity)),'yaw':float(m.yaw_velocity)}
        else:value={'data':list(map(float,m.data))}
        row={'key':key,'receipt_monotonic':now,'receipt_unix_ns':time.time_ns(),'elapsed':now-started,'value':value}
        if hasattr(m,'header'):
            row.update(source_ns=int(m.header.stamp.sec)*10**9+int(m.header.stamp.nanosec),frame=m.header.frame_id)
        try:line=json.dumps(row,ensure_ascii=False,allow_nan=False)
        except ValueError:
            issues[key]=issues.get(key,0)+1;return
        rows.write(line+'\n');counts[key]=counts.get(key,0)+1;latest[key]=row
        vector=value.get('data')
        if vector:
            if key not in limits:limits[key]={'min':vector.copy(),'max':vector.copy()}
            if len(vector)==len(limits[key]['min']):
                limits[key]['min']=[min(x,y) for x,y in zip(limits[key]['min'],vector)]
                limits[key]['max']=[max(x,y) for x,y in zip(limits[key]['max'],vector)]
    topics=[('gamepad',GamepadKeys,'/hardware/gamepad_keys'),('joints',JointState,'/hardware/joint_state'),
        ('joint_targets',JointCommand,'/hardware/joint_command_feedback'),('mode',MotionState,'/motion/motion_state'),
        ('remote_command',DynamicVectorDouble,'/motion/data_monitor/remote/command'),
        ('policy_command',DynamicVectorDouble,'/motion/data_monitor/command_obs'),
        ('odom',Odometry,'/manifold/ODIN2/device0/odometry'),('ros_command',BodyVelCmd,'/motion/body_vel_cmd')]
    subs=[node.create_subscription(t,topic,lambda msg,k=k:receive(k,msg),qos_profile_sensor_data) for k,t,topic in topics]
    required=['gamepad','joints','joint_targets','mode','remote_command','policy_command','odom']
    def write_status(finished=False):
        now=time.monotonic();missing=[k for k in required if k not in latest or now-latest[k]['receipt_monotonic']>1.]
        report={'running':not finished,'motion_commands':False,'recording_only':True,'elapsed':now-started,
            'output':str(a.output),'counts':counts,'received':received,'missing_or_stale':missing,'ready':not missing and not finished,
            'latest':latest,'ranges':limits,'invalid_rows':issues,'ros_velocity_publishers':node.count_publishers('/motion/body_vel_cmd'),
            'clock_note':'Source stamps preserved; receipt clocks do not prove cross-device synchronization'}
        tmp=a.output/'status.tmp';tmp.write_text(json.dumps(report,ensure_ascii=False,indent=2));os.replace(tmp,a.output/'status.json')
        rows.flush()
    timer=node.create_timer(.5,write_status)
    print('RECORDER_STARTED '+str(a.output),flush=True)
    try:
        while not stop and time.monotonic()-started<a.seconds and not (a.output/'STOP').exists():rclpy.spin_once(node,timeout_sec=.1)
    finally:
        write_status(True);rows.close();node.destroy_node();rclpy.shutdown()
        for sig,handler in old.items():signal.signal(sig,handler)
    print('RECORDER_FINISHED',flush=True)


if __name__=='__main__':main()
