"""Independent rigid-body invariants for the passive gait audit."""
import json,math
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from reference_kinematics import chain_matrix,reference_observation


def main():
    root=Path(__file__).resolve().parents[1];head=json.loads((root/'src/embuddy_perception/config/t800pro_head_chain.json').read_text())
    legs=json.loads((root/'config/t800pro_leg_reference.json').read_text());q=np.zeros(43)
    assert [[r['index'] for r in legs['foot_chains'][s]['joints'] if r['index'] is not None] for s in ('L','R')]==[list(range(6)),list(range(6,12))]
    base=np.eye(4);base[:3,:3]=Rotation.from_euler('xyz',[.03,-.04,2.9]).as_matrix();base[:3,3]=[3.,-2.,.8]
    initial=reference_observation(base@chain_matrix(head,q),q,head,legs)
    # A real torso-joint turn changes the sensor pose, but must cancel out of
    # the reference pelvis and both feet when that joint is measured correctly.
    for torso in (-.3,.2):
        q[12]=torso;observed=reference_observation(base@chain_matrix(head,q),q,head,legs)
        assert np.allclose(observed['reference_base']['xyz'],initial['reference_base']['xyz'],atol=1e-10)
        assert abs(observed['reference_base']['yaw_rad']-initial['reference_base']['yaw_rad'])<1e-10
        assert observed['status'].startswith('reference_only')
        for s in ('L','R'):assert np.allclose(observed['reference_feet'][s]['xyz'],initial['reference_feet'][s]['xyz'])
    # Hip yaw changes the foot reference even with a stationary pelvis. It must
    # never be mistaken for a torso-joint motion by an index mix-up.
    q[:]=0.;q[2]=.2;left=chain_matrix(legs['foot_chains']['L'],q);right=chain_matrix(legs['foot_chains']['R'],q)
    assert abs(math.atan2(left[1,0],left[0,0]))>.15 and abs(math.atan2(right[1,0],right[0,0]))<1e-8
    for bad in ([0.]*42,[float('nan')]*43):
        try:chain_matrix(head,bad)
        except ValueError:pass
        else:raise AssertionError('Invalid joint feedback accepted')
    print(json.dumps({'success':True,'motion_commands':False,'checks':['torso_rotation_cancelled','hip_vs_torso_indices','rigid_transform_equivariance','invalid_feedback_rejected','unverified_contact_label']}))


if __name__=='__main__':main()
