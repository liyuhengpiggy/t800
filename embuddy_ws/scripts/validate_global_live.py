"""Read one new live Odin scan and run unseeded 3D matching without publishing poses."""
import json,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from embuddy_mapping.cloud_accumulator import xyz_view
from embuddy_mapping.registration import MapRegistration,load_pcd,transform_points
from embuddy_mapping.global_registration import GlobalRegistration

root=Path(__file__).resolve().parents[1]
bundle=json.loads((root/'data/maps/room_20261126_v2/map_bundle.json').read_text())
rclpy.init();node=Node('embuddy_global_live_validation');messages={}
subs=[node.create_subscription(kind,'/manifold/ODIN2/device0/'+key,
      lambda msg,key=key:messages.update({key:msg}),qos_profile_sensor_data)
      for key,kind in [('cloud/slam',PointCloud2),('odometry',Odometry)]]
started=time.monotonic()
def stamp(msg):return msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
while len(messages)<2 or abs(stamp(messages['cloud/slam'])-stamp(messages['odometry']))>.12:
    rclpy.spin_once(node,timeout_sec=.1)
    if time.monotonic()-started>15:raise RuntimeError('No synchronized live input')
points=xyz_view(messages['cloud/slam']).copy();p=messages['odometry'].pose.pose.position
sensor_position=np.array([p.x,p.y,p.z]);source_stamp=stamp(messages['cloud/slam'])
node.destroy_node();rclpy.shutdown()
registration=MapRegistration(load_pcd(Path(bundle['source_session'])/'map.pcd'))
search=GlobalRegistration(registration,root/'build/global_registration/fpfh_candidates')
started=time.monotonic();found,metrics=search.search(points,sensor_position)
report={'success':found is not None,'elapsed_sec':time.monotonic()-started,'metrics':metrics,
        'source_device_stamp_sec':source_stamp,'source_points':len(points),'initial_pose_supplied':False,
        'scope':'New live scan and saved 3D map, no pose prior. Registration residual is not physical position accuracy.',
        'motion_commands':False}
if found is not None:report['matched_sensor_position']=transform_points(sensor_position[None],found)[0].tolist()
out=root/'data/global_live_validation'/str(time.time_ns());out.mkdir(parents=True)
np.savez_compressed(out/'scan.npz',points=points,sensor_position=sensor_position)
(out/'validation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2),flush=True)
raise SystemExit(0 if report['success'] else 1)
