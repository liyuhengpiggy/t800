"""Read-only body interface, joint-chain and clock audit. Never commands motion."""
import json,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from interface_protocol.msg import JointState,MotionState
from nav_msgs.msg import Odometry
from embuddy_perception.head_mount_audit import base_to_imu

root=Path(__file__).resolve().parents[1]
chain_25=json.loads((root/'src/embuddy_perception/config/t800_head_chain.json').read_text())
chain_43_path=root/'src/embuddy_perception/config/t800pro_head_chain.json'
chain_43=json.loads(chain_43_path.read_text()) if chain_43_path.is_file() else None
rclpy.init();node=Node('embuddy_navigation_readiness');samples={};last={}
def receive(key,msg):
    last[key]=msg
    if hasattr(msg,'header'):
        source=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        samples.setdefault(key,[]).append([time.time(),source])
subs=[node.create_subscription(kind,topic,lambda msg,k=k:receive(k,msg),qos_profile_sensor_data)
      for k,kind,topic in [('joints',JointState,'/hardware/joint_state'),('odom',Odometry,'/manifold/ODIN2/device0/odometry'),('motion',MotionState,'/motion/motion_state')]]
try:
    start=time.monotonic()
    while time.monotonic()-start<6:rclpy.spin_once(node,timeout_sec=.05)
    report={'motion_state':last['motion'].current_motion_task if 'motion' in last else None,
      'body_velocity_publishers':node.count_publishers('/motion/body_vel_cmd'),
      'body_velocity_subscribers':node.count_subscribers('/motion/body_vel_cmd'),
      'clocks':{},'navigation_ready':False,'motion_commands':False,
      'blockers':['Physical body-to-sensor calibration and moving head compensation unvalidated',
                  'Joint/Odin cross-device sampling time synchronization unverified',
                  'Robot footprint, low/negative-obstacle coverage and stopping distance unmeasured']}
    for key,rows in samples.items():
        a=np.array(rows);report['clocks'][key]={'samples':len(a),'source_time_sec':float(a[-1,1]),
          'receipt_minus_source_p50_sec':float(np.median(a[:,0]-a[:,1])),'precision_verified':False}
    if 'joints' in last:
        positions=last['joints'].position
        report['joint_count']=len(positions)
        if len(positions)==43 and chain_43 is not None and np.isfinite(positions).all():
            report['product_detected']='t800pro'
            report['waist_pitch_yaw_rad']=[positions[i] for i in [12,41,42]]
            report['reference_T_BASE_IMU']=base_to_imu(chain_43,positions).tolist()
        elif len(positions)==25 and np.isfinite(positions).all():
            report['product_detected']='t800'
            report['waist_pitch_yaw_rad']=[positions[i] for i in [12,23,24]]
            report['reference_T_BASE_IMU']=base_to_imu(chain_25,positions).tolist()
    out=root/'data/navigation_readiness'/str(time.time_ns());out.mkdir(parents=True)
    (out/'report.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
finally:node.destroy_node();rclpy.shutdown()
