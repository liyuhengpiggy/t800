"""Frozen map/pose Nav2 integration check. ROS79 only; no physical output."""
import argparse,json,math,os,time
from pathlib import Path
import numpy as np,yaml
from PIL import Image
from navigation_policy import load_navigation_grid,load_policy
from navigation_geometry import clearance_grid
from route_path import path_clear


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('map',type=Path)
    p.add_argument('--start',nargs=3,type=float,required=True);p.add_argument('--goal',nargs=3,type=float,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if os.environ.get('ROS_DOMAIN_ID')!='79' or os.environ.get('ROS_LOCALHOST_ONLY')!='1' or os.environ.get('CYCLONEDDS_URI'):
        raise RuntimeError('Isolated ROS79 localhost required')
    if not all(math.isfinite(v) for v in a.start+a.goal):raise ValueError('Finite target required')
    a.output.mkdir(parents=True,exist_ok=False)
    bundle=json.loads((a.map/'map_bundle.json').read_text());cfg,grid,policy=load_navigation_grid(a.map,bundle,load_policy())
    pixels=np.where(grid<0,205,np.where(grid==0,254,0)).astype(np.uint8);Image.fromarray(np.flipud(pixels)).save(a.output/'map.pgm')
    (a.output/'map.yaml').write_text(yaml.safe_dump(dict(cfg,image='map.pgm')))
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import TransformStamped,Twist
    from nav_msgs.msg import Odometry
    from tf2_ros import TransformBroadcaster
    from nav2_isolated_runtime import IsolatedNav2
    rclpy.init();node=Node('embuddy_frozen_nav2_shadow');tf=TransformBroadcaster(node)
    pub=node.create_publisher(Odometry,'/embuddy/nav2_shadow/odom',10);velocities=[]
    sub=node.create_subscription(Twist,'/embuddy/nav2_shadow/cmd_vel',lambda m:velocities.append([time.monotonic(),m.linear.x,m.linear.y,m.angular.z]),10)
    def tick():
        stamp=node.get_clock().now().to_msg();world=TransformStamped();world.header.frame_id='map';world.child_frame_id='odom';world.header.stamp=stamp;world.transform.rotation.w=1.
        body=TransformStamped();body.header.frame_id='odom';body.child_frame_id='base_link';body.header.stamp=stamp
        body.transform.translation.x,body.transform.translation.y=map(float,a.start[:2]);body.transform.rotation.z=math.sin(a.start[2]/2);body.transform.rotation.w=math.cos(a.start[2]/2)
        tf.sendTransform([world,body]);m=Odometry();m.header=body.header;m.child_frame_id='base_link'
        m.pose.pose.position.x,m.pose.pose.position.y=map(float,a.start[:2]);m.pose.pose.orientation=body.transform.rotation;pub.publish(m)
    timer=node.create_timer(.05,tick)
    def spin():rclpy.spin_once(node,timeout_sec=.005)
    runtime=IsolatedNav2(node,spin,a.output/'map.yaml',a.output/'runtime')
    report={'success':False,'scope':'Frozen pose with real Nav2; no robot bridge or physical validation','motion_commands':False,'map_policy':policy}
    try:
        until=time.monotonic()+.5
        while time.monotonic()<until:spin()
        runtime.start();path=runtime.plan(a.start,a.goal);points=[[m.pose.position.x,m.pose.position.y] for m in path.poses]
        walk=clearance_grid(grid,np.zeros(grid.shape,bool),cfg['resolution'],.45+cfg['resolution']*.71)
        if not path_clear(points,walk,cfg['resolution'],cfg['origin']):raise RuntimeError('Independent body clearance failed')
        runtime.follow(path);until=time.monotonic()+2.
        while time.monotonic()<until:spin()
        runtime.cancel()
        if not any(abs(v[1])+abs(v[3])>.01 for v in velocities):raise RuntimeError('No desired velocity')
        if node.count_publishers('/motion/body_vel_cmd'):raise RuntimeError('Unexpected physical-topic publisher in isolated domain')
        report.update(success=True,path=points,desired_velocities=velocities,independent_clearance_passed=True)
    finally:
        runtime.close();node.destroy_node();rclpy.shutdown();(a.output/'result.json').write_text(json.dumps(report,indent=2))
    print(json.dumps({k:v for k,v in report.items() if k not in ('path','desired_velocities')}))


if __name__=='__main__':main()
