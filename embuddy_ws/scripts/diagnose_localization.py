"""Read-only fixed-scan comparison: global search vs an explicit identity seed.

Identity is a diagnostic hypothesis about odometry epochs, never ground truth.
No pose, transform, mode request or velocity is published.
"""
import argparse,hashlib,json,time
from pathlib import Path
import numpy as np
from embuddy_mapping.registration import MapRegistration,load_pcd
from embuddy_mapping.global_registration import GlobalRegistration,record_search


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map');parser.add_argument('--output',required=True);parser.add_argument('--helper',required=True)
    parser.add_argument('--scan');args=parser.parse_args()
    directory=Path(args.map);output=Path(args.output);output.mkdir(parents=True,exist_ok=False)
    bundle=json.loads((directory/'map_bundle.json').read_text());pcd=Path(bundle['source_session'])/'map.pcd'
    assert hashlib.sha256(pcd.read_bytes()).hexdigest()==bundle['source_pcd_sha256']
    if args.scan:
        with np.load(args.scan,allow_pickle=False) as data:
            points=data['points'];sensor=data['sensor_position']
        stamp=None
    else:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import PointCloud2
        from embuddy_mapping.cloud_accumulator import xyz_view
        rclpy.init();node=Node('embuddy_localization_diagnostic_capture',enable_rosout=False,start_parameter_services=False);messages={}
        def ns(m):return m.header.stamp.sec*10**9+m.header.stamp.nanosec
        subs=[node.create_subscription(kind,'/manifold/ODIN2/device0/'+key,
              lambda m,k=key:messages.update({k:m}),qos_profile_sensor_data) for key,kind in [('cloud/slam',PointCloud2),('odometry',Odometry)]]
        end=time.monotonic()+15
        try:
            while (len(messages)<2 or abs(ns(messages['cloud/slam'])-ns(messages['odometry']))>120000000) and time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
            assert len(messages)==2 and abs(ns(messages['cloud/slam'])-ns(messages['odometry']))<=120000000
            assert all(m.header.frame_id=='device0/odom' for m in messages.values())
            points=xyz_view(messages['cloud/slam']).copy();p=messages['odometry'].pose.pose.position;sensor=np.array([p.x,p.y,p.z]);stamp=ns(messages['cloud/slam'])
        finally:node.destroy_node();rclpy.shutdown()
    np.savez_compressed(output/'scan.npz',points=points,sensor_position=sensor)
    print('Captured one fixed scan; comparing both methods with unchanged acceptance limits',flush=True)
    registration=MapRegistration(load_pcd(pcd))
    mask=np.isfinite(points).all(axis=1);distance=np.linalg.norm(points-sensor,axis=1)
    filtered=points[mask&(distance>.65)&(distance<12)]
    seeded,local=registration.align(filtered,np.eye(4),min_overlap=.75,max_rmse=.10,min_observability=.001,max_correction_m=1.5,max_correction_rad=.5)
    print(json.dumps({'identity_seed_control':local,'seed_is_assumption_not_ground_truth':True}),flush=True)
    search=GlobalRegistration(registration,args.helper,bundle);started=time.monotonic()
    try:found,metrics=search.search(points,sensor)
    except Exception as e:found=None;metrics={'accepted':False,'reason':str(e),'search_exception':True}
    report={'map':str(directory),'map_sha256':bundle['source_pcd_sha256'],'source_stamp_ns':stamp,
            'raw_source_points':len(points),'sensor_position_in_current_odom':sensor.tolist(),
            'identity_seed_control':local,'identity_seed_refined_transform':seeded.tolist(),
            'identity_seed_is_unverified_epoch_assumption':True,'global_metrics':metrics,
            'global_transform':None if found is None else found.tolist(),'global_seconds':time.monotonic()-started,
            'motion_commands':False,'pose_published':False}
    (output/'diagnostic.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report),flush=True)


if __name__=='__main__':main()
