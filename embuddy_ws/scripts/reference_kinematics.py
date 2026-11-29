"""Reference-only joint transforms; does not certify foot contact or calibration."""
import math
import numpy as np
from scipy.spatial.transform import Rotation


def chain_matrix(chain,positions):
    positions=np.asarray(positions,float)
    if positions.shape!=(43,) or not np.isfinite(positions).all():raise ValueError('Expected 43 finite joint positions')
    result=np.eye(4)
    for joint in chain['joints']:
        if joint['type'] not in ('fixed','revolute'):raise ValueError('Unsupported reference joint')
        origin=np.eye(4);origin[:3,3]=joint['xyz'];origin[:3,:3]=Rotation.from_euler('xyz',joint['rpy']).as_matrix()
        motion=np.eye(4);index=joint['index']
        if index is not None:
            if joint['type']!='revolute' or not isinstance(index,int) or not 0<=index<43:raise ValueError('Invalid joint index')
            axis=np.asarray(joint['axis'],float);norm=float(np.linalg.norm(axis))
            if not math.isfinite(norm) or norm<1e-9:raise ValueError('Invalid joint axis')
            motion[:3,:3]=Rotation.from_rotvec(axis/norm*positions[index]).as_matrix()
        result=result@origin@motion
    return result


def pose_summary(matrix):
    return {'xyz':matrix[:3,3].tolist(),'quaternion_xyzw':Rotation.from_matrix(matrix[:3,:3]).as_quat().tolist(),
            'yaw_rad':float(math.atan2(matrix[1,0],matrix[0,0]))}


def reference_observation(sensor_matrix,positions,head_chain,leg_model):
    sensor_matrix=np.asarray(sensor_matrix,float)
    if sensor_matrix.shape!=(4,4) or not np.isfinite(sensor_matrix).all():raise ValueError('Invalid sensor transform')
    if leg_model['joint_count']!=43:raise ValueError('Wrong reference joint count')
    base=sensor_matrix@np.linalg.inv(chain_matrix(head_chain,positions))
    return {'reference_base':pose_summary(base),'reference_feet':{side:pose_summary(base@chain_matrix(chain,positions))
            for side,chain in leg_model['foot_chains'].items()},'status':'reference_only_contact_and_physical_calibration_unverified'}
