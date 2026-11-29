"""Capture time-matched lidar/odometry for obstacle diagnosis; subscribe only."""
import argparse,json,time,urllib.request
from collections import deque
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from geometry_msgs.msg import TransformStamped
from scipy.spatial import cKDTree
from embuddy_mapping.cloud_accumulator import xyz_view
from embuddy_mapping.registration import pose_matrix,transform_points


def clusters(points):
    if not len(points):return []
    cells,ids=np.unique(np.floor(points/.05).astype(int),axis=0,return_index=True)
    sample=points[ids];tree=cKDTree(sample);seen=set();result=[]
    for i in range(len(sample)):
        if i in seen:continue
        group=[];queue=[i];seen.add(i)
        while queue:
            j=queue.pop();group.append(j)
            for k in tree.query_ball_point(sample[j],.15):
                if k not in seen:seen.add(k);queue.append(k)
        if len(group)<3:continue
        values=sample[group]
        result.append({'voxels':len(group),'center_sensor_xyz':values.mean(0).tolist(),
                       'min_sensor_xyz':values.min(0).tolist(),'max_sensor_xyz':values.max(0).tolist()})
    return sorted(result,key=lambda row:row['voxels'],reverse=True)[:20]


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);a=p.parse_args()
    output=Path(a.output);output.mkdir(parents=True,exist_ok=False)
    state=json.load(urllib.request.urlopen('http://127.0.0.1:8088/api/state',timeout=6))
    (output/'console.json').write_text(json.dumps(state))
    directory=Path('/home/ubuntu/embuddy_ws/data')/state['selected']
    bundle=json.loads((directory/'map_bundle.json').read_text())
    (output/'map_bundle.json').write_text(json.dumps(bundle,indent=2))
    normal=np.array(bundle['floor_normal']);offset=bundle['floor_offset']
    rclpy.init();node=Node('embuddy_obstacle_diagnostic',enable_rosout=False,start_parameter_services=False)
    odoms=deque(maxlen=80);transforms=deque(maxlen=80);captured=[];last=[None];raw=[None]
    def ns(m):return m.header.stamp.sec*10**9+m.header.stamp.nanosec
    def matrix(m):
        p,q=m.position,m.orientation
        return pose_matrix([p.x,p.y,p.z],[q.x,q.y,q.z,q.w])
    def receive_cloud(msg):
        if last[0] is not None and ns(msg)-last[0]<600000000:return
        odom=min(odoms,key=lambda m:abs(ns(m)-ns(msg)),default=None)
        tf=min(transforms,key=lambda m:abs(ns(m)-ns(msg)),default=None)
        if odom is None or tf is None or max(abs(ns(odom)-ns(msg)),abs(ns(tf)-ns(msg)))>150000000:return
        t=tf.transform;p,q=t.translation,t.rotation
        world_to_map=pose_matrix([p.x,p.y,p.z],[q.x,q.y,q.z,q.w])
        sensor_to_world=matrix(odom.pose.pose)
        points=xyz_view(msg).copy();points=points[np.isfinite(points).all(1)]
        relative=transform_points(points,np.linalg.inv(sensor_to_world));mapped=transform_points(points,world_to_map)
        height=mapped@normal+offset
        near=np.linalg.norm(relative[:,:2],axis=1)<3
        mask=near&(height>.10)&(height<2.10)
        index=len(captured);np.savez_compressed(output/('scan_'+str(index)+'.npz'),
             points=points,relative=relative,height=height,sensor_to_world=sensor_to_world,world_to_map=world_to_map)
        report={'stamp_ns':ns(msg),'odom_delta_ns':ns(odom)-ns(msg),'transform_delta_ns':ns(tf)-ns(msg),
                'frame':msg.header.frame_id,'obstacle_points_within_3m':int(mask.sum()),
                'near_range_percentiles_m':np.percentile(np.linalg.norm(relative[mask],axis=1),[0,10,50,90,100]).tolist() if mask.any() else [],
                'clusters':clusters(relative[mask])}
        captured.append(report);last[0]=ns(msg)
        print(json.dumps(report),flush=True)
    subs=[node.create_subscription(Odometry,'/manifold/ODIN2/device0/odometry',odoms.append,qos_profile_sensor_data),
          node.create_subscription(TransformStamped,'/embuddy/localization/map_to_odom',transforms.append,10),
          node.create_subscription(PointCloud2,'/manifold/ODIN2/device0/cloud/slam',receive_cloud,qos_profile_sensor_data),
          node.create_subscription(PointCloud2,'/manifold/ODIN2/device0/cloud/raw',lambda m:raw.__setitem__(0,m),qos_profile_sensor_data)]
    end=time.monotonic()+15
    try:
        while len(captured)<6 and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
        if raw[0] is not None:
            msg=raw[0];points=xyz_view(msg).copy()
            fields=[{'name':f.name,'offset':f.offset,'datatype':f.datatype,'count':f.count} for f in msg.fields]
            extras={}
            types={1:'i1',2:'u1',3:'i2',4:'u2',5:'i4',6:'u4',7:'f4',8:'f8'}
            for field in msg.fields:
                if field.name in ('x','y','z') or field.datatype not in types or field.count!=1:continue
                dtype=np.dtype(('>' if msg.is_bigendian else '<')+types[field.datatype])
                extras[field.name]=np.ndarray((msg.height,msg.width),dtype=dtype,buffer=bytes(msg.data),
                                     offset=field.offset,strides=(msg.row_step,msg.point_step)).reshape(-1).copy()
            np.savez_compressed(output/'raw.npz',points=points,stamp_ns=ns(msg),**extras)
            print(json.dumps({'raw_frame':msg.header.frame_id,'raw_points':len(points),'raw_fields':fields,
                             'extra_ranges':{k:np.percentile(v[np.isfinite(v)],[0,10,50,90,100]).tolist() for k,v in extras.items()}}),flush=True)
    finally:node.destroy_node();rclpy.shutdown()
    report={'samples':captured,'motion_commands':False,'selected':state['selected']}
    (output/'report.json').write_text(json.dumps(report,indent=2));assert captured,'No time-matched cloud/pose/transform'


if __name__=='__main__':main()
