"""Record a stationary reference body pose and a 2m map goal; subscribe only."""
import argparse,json,math,time,urllib.request
from collections import deque
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from interface_protocol.msg import JointState
from scipy.spatial.transform import Rotation
from embuddy_mapping.registration import pose_matrix
from embuddy_perception.head_mount_audit import base_to_imu


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True)
    p.add_argument('--bearing-deg',type=float,default=0.);a=p.parse_args()
    if not math.isfinite(a.bearing_deg) or abs(a.bearing_deg)>35:p.error('Trial bearing must be within 35deg')
    root=Path(__file__).resolve().parents[1];state=json.load(urllib.request.urlopen('http://127.0.0.1:8088/api/state',timeout=8))
    assert state['localized'],'Fresh localization required'
    directory=root/'data'/state['selected'];bundle=json.loads((directory/'map_bundle.json').read_text())
    chain=json.loads((root/'src/embuddy_perception/config/t800pro_head_chain.json').read_text())
    rclpy.init();node=Node('embuddy_trial_goal_capture',enable_rosout=False,start_parameter_services=False)
    joints=deque(maxlen=200);rows=[]
    def receive_joint(msg):
        values=np.array(msg.position,float)
        if len(values)==43 and np.isfinite(values).all():joints.append((time.monotonic(),values))
    def receive_pose(msg):
        now=time.monotonic()
        if msg.header.frame_id!=bundle['frame_id'] or not joints:return
        joint=min(joints,key=lambda row:abs(row[0]-now))
        if abs(joint[0]-now)>.08:return
        p,q=msg.pose.position,msg.pose.orientation
        matrix=pose_matrix([p.x,p.y,p.z],[q.x,q.y,q.z,q.w])@np.linalg.inv(base_to_imu(chain,joint[1]))
        rows.append({'at':now,'body_xy':matrix[:2,3].tolist(),'yaw':float(Rotation.from_matrix(matrix[:3,:3]).as_euler('xyz')[2]),
                     'source_ns':msg.header.stamp.sec*10**9+msg.header.stamp.nanosec})
    subs=[node.create_subscription(JointState,'/hardware/joint_state',receive_joint,qos_profile_sensor_data),
          node.create_subscription(PoseStamped,'/embuddy/localization/sensor_pose',receive_pose,10)]
    end=time.monotonic()+10
    try:
        while (len(rows)<25 or rows[-1]['at']-rows[0]['at']<2.4) and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.02)
    finally:node.destroy_node();rclpy.shutdown()
    assert len(rows)>=20,'Insufficient pose samples'
    rows=rows[-25:];times=np.array([r['at'] for r in rows]);positions=np.array([r['body_xy'] for r in rows])
    center=np.median(positions,axis=0);angles=np.array([r['yaw'] for r in rows]);yaw=float(math.atan2(np.sin(angles).mean(),np.cos(angles).mean()))
    assert np.max(np.linalg.norm(positions-center,axis=1))<.04,'Robot or localization moving during target capture'
    assert np.max(np.abs(np.arctan2(np.sin(angles-yaw),np.cos(angles-yaw))))<.04,'Heading not stationary'
    assert np.max(np.diff(times))<.35,'Pose cadence too slow for executor'
    bearing=math.atan2(math.sin(yaw+math.radians(a.bearing_deg)),math.cos(yaw+math.radians(a.bearing_deg)))
    goal=[float(center[0]+2*math.cos(bearing)),float(center[1]+2*math.sin(bearing)),bearing]
    report={'selected':state['selected'],'map_directory':str(directory),'map_version':bundle['map_version'],
            'reference_body_pose':[float(center[0]),float(center[1]),yaw],'goal':goal,'bearing_offset_deg':a.bearing_deg,
            'pose_interval_max_sec':float(np.max(np.diff(times))),'samples':rows,
            'pose_reference':'official_reference_body_chain_unverified','motion_commands':False}
    a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(report,indent=2))
    print(json.dumps({k:v for k,v in report.items() if k!='samples'}),flush=True)


if __name__=='__main__':main()
