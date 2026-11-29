"""Passive joint/pose/gamepad audit. No command publishers or control services."""
import argparse,hashlib,json,math,os,signal,time
from collections import Counter,deque
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from navigation_feedback import PoseTransformPairs
from reference_kinematics import reference_observation


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--seconds',type=float,default=240.);p.add_argument('--map-version',required=True)
    a=p.parse_args()
    if not 10<=a.seconds<=300:p.error('Capture duration must be 10..300 seconds')
    if os.environ.get('PRODUCT')!='t800pro':p.error('Source the t800pro factory environment')
    root=Path(__file__).resolve().parents[1];head_path=root/'src/embuddy_perception/config/t800pro_head_chain.json';leg_path=root/'config/t800pro_leg_reference.json'
    head=json.loads(head_path.read_text());legs=json.loads(leg_path.read_text());assert head['model_commit']==legs['model_commit']
    a.output.mkdir(parents=True,exist_ok=False)
    (a.output/'metadata.json').write_text(json.dumps({'motion_commands':False,'created_unix':time.time(),
        'head_chain_sha256':hashlib.sha256(head_path.read_bytes()).hexdigest(),'leg_model':legs,'map_version':a.map_version,
        'joint_pairing':'nearest_receipt_only_hardware_sync_unverified','foot_contact_observed':False,
        'reference_kinematics_physically_verified':False},indent=2))
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from interface_protocol.msg import JointState,JointCommand,GamepadKeys,MotionState
    from geometry_msgs.msg import PoseStamped,TransformStamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    node=Node('embuddy_passive_gait_audit',enable_rosout=False,start_parameter_services=False)
    counts=Counter();latest={};joints=deque(maxlen=300);pairs=PoseTransformPairs();stopping=False;last_joint=0.;error=''
    files={k:(a.output/(k+'.jsonl')).open('w') for k in ('samples','joints')}
    def stamp(m):return m.header.stamp.sec*10**9+m.header.stamp.nanosec
    def write(key,value):files[key].write(json.dumps(value,allow_nan=False)+'\n');counts[key]+=1
    def joint(m):
        nonlocal last_joint
        now=time.monotonic();q=list(map(float,m.position));v=list(map(float,getattr(m,'velocity',[])))
        if len(q)!=43 or not all(math.isfinite(x) for x in q):counts['invalid_joints']+=1;return
        value={'at':now,'source_stamp_ns':stamp(m),'position':q,'velocity':v if all(math.isfinite(x) for x in v) else None}
        joints.append(value);latest['joint']=value
        if now-last_joint>=.045:write('joints',value);last_joint=now
    def pose_pair(kind,m):
        now=time.monotonic();entry={'at':now,'message':m}
        pair=pairs.push(kind,stamp(m),entry)
        if not pair or not joints:return
        pose_entry=pair['pose'];msg=pose_entry['message'];q=min(joints,key=lambda j:abs(j['at']-pose_entry['at']))
        delta=abs(q['at']-pose_entry['at'])
        if delta>.08:counts['unpaired_pose']+=1;return
        t=pair['transform']['message']
        if t.header.frame_id!=msg.header.frame_id or t.child_frame_id!='device0/odom':counts['invalid_frames']+=1;return
        pos=msg.pose.position;rot=msg.pose.orientation;quat=[rot.x,rot.y,rot.z,rot.w];xyz=[pos.x,pos.y,pos.z]
        if not all(math.isfinite(x) for x in xyz+quat) or not .9<sum(x*x for x in quat)<1.1:counts['invalid_pose']+=1;return
        matrix=np.eye(4);matrix[:3,3]=xyz;matrix[:3,:3]=Rotation.from_quat(quat).as_matrix()
        observation=reference_observation(matrix,q['position'],head,legs)
        latest['pose_receipt']={'at':pose_entry['at']}
        write('samples',{'at':pose_entry['at'],'written_at':now,'source_stamp_ns':stamp(msg),'frame_id':msg.header.frame_id,
            'sensor_xyz':xyz,'sensor_quaternion_xyzw':quat,'joint':q,'joint_pair_delta_sec':delta,
            'reference':observation,'context':dict(latest) | {'joint':None},
            'map_to_odom':{'translation':[t.transform.translation.x,t.transform.translation.y,t.transform.translation.z],
                'quaternion_xyzw':[t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w]}})
    def gamepad(m):latest['gamepad']={'at':time.monotonic(),'connected':bool(m.hardware_connected),'analog':list(map(float,m.analog_states)),'digital':list(map(int,m.digital_states))}
    def odom(m):
        x=m.pose.pose.position;q=m.pose.pose.orientation
        latest['odom']={'at':time.monotonic(),'source_stamp_ns':stamp(m),'xyz':[x.x,x.y,x.z],'quaternion_xyzw':[q.x,q.y,q.z,q.w]}
    def feedback(m):latest['joint_command_feedback']={'at':time.monotonic(),'position':list(map(float,m.position))}
    def local(m):latest['localization']={'at':time.monotonic(),'value':json.loads(m.data)}
    subs=[node.create_subscription(typ,topic,callback,qos_profile_sensor_data) for typ,topic,callback in [
        (JointState,'/hardware/joint_state',joint),(JointCommand,'/hardware/joint_command_feedback',feedback),
        (GamepadKeys,'/hardware/gamepad_keys',gamepad),(MotionState,'/motion/motion_state',lambda m:latest.update(mode={'at':time.monotonic(),'state':m.current_motion_task})),
        (PoseStamped,'/embuddy/localization/sensor_pose',lambda m:pose_pair('pose',m)),
        (TransformStamped,'/embuddy/localization/map_to_odom',lambda m:pose_pair('transform',m)),
        (Odometry,'/manifold/ODIN2/device0/odometry',odom),(String,'/embuddy/localization/status',local)]]
    started=time.monotonic();last_flush=0.
    def end(*_):
        nonlocal stopping
        stopping=True
    old={sig:signal.signal(sig,end) for sig in (signal.SIGINT,signal.SIGTERM)}
    try:
        while not stopping and time.monotonic()-started<a.seconds:
            rclpy.spin_once(node,timeout_sec=.02);now=time.monotonic()
            if now-last_flush<.5:continue
            last_flush=now
            for f in files.values():f.flush()
            recent=all(k in latest and now-latest[k]['at']<.35 for k in ('joint','gamepad','mode','localization','pose_receipt'))
            publishers=node.count_publishers('/motion/body_vel_cmd')
            ready=counts['samples']>=8 and recent and latest['gamepad']['connected'] and latest['localization']['value'].get('valid') and latest['localization']['value'].get('map_version')==a.map_version and publishers==0
            state={'ready':bool(ready),'at':now,'counts':dict(counts),'body_velocity_publishers':publishers,'motion_commands':False,'duration_sec':now-started}
            tmp=a.output/'status.tmp';tmp.write_text(json.dumps(state));tmp.replace(a.output/'status.json')
            if publishers:raise ValueError('Motion publisher appeared; end passive-only audit')
    except Exception as exc:error=repr(exc)
    finally:
        for f in files.values():f.close()
        node.destroy_node();rclpy.shutdown()
        for sig,handler in old.items():signal.signal(sig,handler)
        summary={'motion_commands':False,'duration_sec':time.monotonic()-started,'counts':dict(counts),'error':error,'finished':True}
        (a.output/'summary.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary),flush=True)
    return 1 if error else 0


if __name__=='__main__':raise SystemExit(main())
