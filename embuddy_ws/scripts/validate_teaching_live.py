"""Real ROS startup/shutdown and data-preservation check; never records a point."""
import hashlib,json,os,signal,subprocess,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

assert os.environ.get('ROS_DOMAIN_ID')=='69'
root=Path(__file__).resolve().parents[1];directory=root/'data/maps/room_20261126_v2'
out=root/'data/waypoint_validation';out.mkdir(parents=True,exist_ok=True)
def digests():return {name:hashlib.sha256((directory/name).read_bytes()).hexdigest() for name in ['points.yaml','routes.yaml']}
before=digests();rclpy.init();node=Node('embuddy_teaching_live_validation');data={};app=None
subscription=node.create_subscription(String,'/embuddy/teaching/body_candidate',lambda msg:data.update(json.loads(msg.data)),10)
try:
    start=time.monotonic()
    while time.monotonic()-start<1:rclpy.spin_once(node,timeout_sec=.1)
    assert node.count_publishers('/embuddy/teaching/body_candidate')==0,'Existing teaching node; do not duplicate'
    with (out/'live_node.log').open('w') as log:
        app=subprocess.Popen(['python3',str(root/'scripts/teach_points_node.py'),str(directory)],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        start=time.monotonic()
        while not data and time.monotonic()-start<8:
            rclpy.spin_once(node,timeout_sec=.1);assert app.poll() is None,(out/'live_node.log').read_text()
        assert data and not data['valid'] and not data['executable'],data
        assert data['map_version']==json.loads((directory/'map_bundle.json').read_text())['map_version']
        publishers=node.count_publishers('/motion/body_vel_cmd')
        os.killpg(app.pid,signal.SIGINT);app.wait(timeout=5)
    assert app.returncode==0,(out/'live_node.log').read_text()
    assert before==digests(),'Real teaching files must not change during validation'
    report={'success':True,'candidate':data,'exit_code':app.returncode,'teaching_file_hashes':before,
            'data_unchanged':True,'body_velocity_publishers_observed':publishers,'motion_commands':False,
            'scope':'Real ROS node startup, invalid-for-execution gate and clean shutdown; no physical calibration or point capture'}
    (out/'live.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2),flush=True)
finally:
    if app and app.poll() is None:os.killpg(app.pid,signal.SIGINT);app.wait(timeout=5)
    node.destroy_node();rclpy.shutdown()
