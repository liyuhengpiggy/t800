"""Read-only live 3D localization + 2D marker acceptance, same sensor epoch."""
import argparse,json,math,os,signal,subprocess,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped,PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from visualization_msgs.msg import MarkerArray,Marker
from scipy.spatial.transform import Rotation

parser=argparse.ArgumentParser();parser.add_argument('--gui',action='store_true');parser.add_argument('--auto',action='store_true');parser.add_argument('--preview',action='store_true');args=parser.parse_args()
assert os.environ.get('ROS_DOMAIN_ID')=='69'
root=Path(__file__).resolve().parents[1]
out=root/'data/localization_live_validation'/str(time.time_ns());out.mkdir(parents=True)
environment=dict(os.environ)
if args.gui and not environment.get('DISPLAY'):
 for p in Path('/proc').glob('[0-9]*/environ'):
  try:
   values=dict(x.split(b'=',1) for x in p.read_bytes().split(b'\0') if b'=' in x)
   if b'bash' in p.parent.joinpath('cmdline').read_bytes() and values.get(b'DISPLAY',b'').startswith(b'localhost:'):
    for key in [b'DISPLAY',b'XAUTHORITY']:
     if key in values:environment[key.decode()]=values[key].decode()
    break
  except OSError:pass
 assert environment.get('DISPLAY'),'No active X11 connection'
rclpy.init();node=Node('embuddy_localization_live_validation')
data={}
subscriptions=[node.create_subscription(kind,topic,lambda msg,key=key:data.update({key:msg}),qos)
 for kind,topic,key,qos in [(String,'/embuddy/localization/status','status',10),
 (PoseStamped,'/embuddy/localization/sensor_pose','pose',10),
 (MarkerArray,'/embuddy/localization/display','markers',10),
 (Odometry,'/manifold/ODIN2/device0/odometry','odom',qos_profile_sensor_data)]]
initial_pub=node.create_publisher(PoseWithCovarianceStamped,'/embuddy/localization/initial_pose_2d',10)
preview_sub=node.create_subscription(String,'/embuddy/navigation/preview_status',lambda msg:data.update({'preview':msg}),10)
command=['python3',str(root/'scripts/localize_console.py')]
if not args.auto:command+=['--manual']
if args.preview:command+=['--navigation-preview']
if not args.gui:command+=['--no-rviz']
with (out/'console.log').open('w') as log:
 app=subprocess.Popen(command,env=environment,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
def wait_until(predicate,seconds=45):
 end=time.monotonic()+seconds
 while not predicate() and time.monotonic()<end:
  rclpy.spin_once(node,timeout_sec=.1)
  assert app.poll() is None,(out/'console.log').read_text()
 assert predicate(),(out/'console.log').read_text()
try:
 if not args.auto:
  wait_until(lambda:'status' in data and json.loads(data['status'].data)['state']=='WAITING_FOR_INITIAL_POSE' and 'odom' in data and initial_pub.get_subscription_count()>0)
  prior=PoseWithCovarianceStamped();prior.header.frame_id='embuddy/map'
  odom=data['odom'].pose.pose
  prior.pose.pose.position.x=odom.position.x+.15;prior.pose.pose.position.y=odom.position.y-.10
  q=odom.orientation
  yaw=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_euler('xyz')[2]+.05
  prior.pose.pose.orientation.z=math.sin(yaw/2);prior.pose.pose.orientation.w=math.cos(yaw/2)
  initial_pub.publish(prior)
 wait_until(lambda:'markers' in data and data['markers'].markers[0].action==Marker.ADD and
            json.loads(data['status'].data).get('valid') and 'pose' in data,seconds=180 if args.auto else 45)
 if args.gui:
  wait_until(lambda:any('rviz' in info.node_name.lower() for info in node.get_subscriptions_info_by_topic('/embuddy/localization/display')))
 end=time.monotonic()+4
 valid_samples=0
 while time.monotonic()<end:
  rclpy.spin_once(node,timeout_sec=.1)
  assert app.poll() is None,(out/'console.log').read_text()
  if json.loads(data['status'].data).get('valid'):valid_samples+=1
 assert valid_samples>10
 status=json.loads(data['status'].data);pose=data['pose'].pose;marker=data['markers'].markers[0]
 if args.preview:
  wait_until(lambda:'preview' in data and json.loads(data['preview'].data)['obstacle_cells']>0)
  if args.gui:
   wait_until(lambda:any('rviz' in info.node_name.lower() for info in node.get_subscriptions_info_by_topic('/embuddy/navigation/preview_path')))
 assert marker.action==Marker.ADD and marker.header.frame_id=='embuddy/map'
 # No motion is commanded; marker and pose delivery may differ by one 0.5s tick.
 marker_error=math.hypot(marker.pose.position.x-pose.position.x,marker.pose.position.y-pose.position.y)
 assert marker_error<.15,marker_error
 report={'success':True,'status':status,'projected_xy':[marker.pose.position.x,marker.pose.position.y],
  'sensor_pose_xyz':[pose.position.x,pose.position.y,pose.position.z],'display_pose_difference_m':marker_error,
  'scope':'Real live scans, unseeded global search.' if args.auto else 'Real live scans, prior assisted, same sensor epoch. Not a physical restart accuracy test.',
  'initial_pose_supplied':not args.auto,
  'navigation_preview':json.loads(data['preview'].data) if args.preview else None,
  'rviz_x11_tested':args.gui,'motion_commands':False}
finally:
 if app.poll() is None:os.killpg(app.pid,signal.SIGINT);app.wait(timeout=40)
 node.destroy_node();rclpy.shutdown()
assert app.returncode==0,(out/'console.log').read_text()
if args.gui:
 log=root/'data/maps/room_20261126_v2/viewer.log'
 assert '[ERROR]' not in log.read_text(),log.read_text()
(out/'validation.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2),flush=True)
