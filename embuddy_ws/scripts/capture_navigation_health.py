"""Subscribe-only timing audit for navigation feedback. Never creates commands."""
import argparse,json,time
from collections import defaultdict,deque
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped,TransformStamped
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    rclpy.init();node=Node('embuddy_navigation_timing_audit');latest={};events=[];samples=[];counts=defaultdict(int);subs=[]
    def receive(key,msg):
        now=time.monotonic();stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        latest[key]=(now,stamp);counts[key]+=1;events.append([now,key,stamp])
    for key,kind,topic in [('pose',PoseStamped,'/embuddy/localization/sensor_pose'),
        ('transform',TransformStamped,'/embuddy/localization/map_to_odom'),
        ('cloud',PointCloud2,'/manifold/ODIN2/device0/cloud/slam'),('odom',Odometry,'/manifold/ODIN2/device0/odometry')]:
        subs.append(node.create_subscription(kind,topic,lambda msg,key=key:receive(key,msg),qos_profile_sensor_data))
    def sample():
        if len(latest)<4:return
        now=time.monotonic();samples.append({'at':now,'age':{k:now-v[0] for k,v in latest.items()},
            'pose_tf_sec':(latest['pose'][1]-latest['transform'][1])/1e9,
            'cloud_tf_sec':(latest['cloud'][1]-latest['transform'][1])/1e9,
            'odom_tf_sec':(latest['odom'][1]-latest['transform'][1])/1e9})
    timer=node.create_timer(.01,sample);end=time.monotonic()+20
    try:
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.01)
    finally:node.destroy_node();rclpy.shutdown()
    summary={'counts':dict(counts),'samples':len(samples),'motion_commands':False}
    if samples:
        summary.update(max_abs_pose_tf_sec=max(abs(s['pose_tf_sec']) for s in samples),
            max_abs_cloud_tf_sec=max(abs(s['cloud_tf_sec']) for s in samples),
            mismatched_samples=sum(abs(s['pose_tf_sec'])>.15 or abs(s['cloud_tf_sec'])>.2 for s in samples),
            max_receipt_age_sec={k:max(s['age'][k] for s in samples) for k in latest})
    a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps({'summary':summary,'events':events,'samples':samples}))
    print(json.dumps(summary),flush=True)


if __name__=='__main__':main()
