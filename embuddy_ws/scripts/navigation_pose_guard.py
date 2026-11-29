"""Check source-time motion bounds separately from map-registration jumps."""
import math
import numpy as np
from scipy.spatial.transform import Rotation


def pose_step_fault(previous,pose,previous_stamp,stamp,previous_transform,transform,body_z=0.):
    dt=(stamp-previous_stamp)*1e-9
    step=math.dist(previous[:2],pose[:2]);angle=abs(math.atan2(math.sin(pose[2]-previous[2]),math.cos(pose[2]-previous[2])))
    point=np.array([pose[0],pose[1],body_z,1.])
    correction=float(np.linalg.norm((previous_transform@np.linalg.inv(transform)@point)[:3]-point[:3]))
    rotation=float(Rotation.from_matrix(transform[:3,:3]@previous_transform[:3,:3].T).magnitude())
    details={'source_interval_sec':dt,'body_step_m':step,'body_angle_step_rad':angle,
             'map_correction_m':correction,'map_rotation_rad':rotation}
    if dt<0 or dt>.4:return 'Body pose source clock discontinuity',details
    if correction>.12 or rotation>.10:return 'Map-to-odometry transform discontinuity',details
    # Previous 0.95 trials reached ~0.78m/s; permit bounded gait transients.
    # Use source time, not a fixed 15cm allowance per planner iteration.
    if step>.04+1.5*max(.02,dt) or angle>.04+1.5*max(.02,dt):
        return 'Body pose velocity discontinuity',details
    return '',details
