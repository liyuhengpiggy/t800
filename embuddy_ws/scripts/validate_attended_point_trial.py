"""Delayed-plant goal arrival and fault tests; no robot interfaces."""
import json,math
from collections import deque
import numpy as np
from attended_point_trial import AttendedPointTrial
from point_follower import wrap
from navigation_pose_guard import pose_step_fault
from navigation_feedback import PoseTransformPairs


def make(bearing=0.):
    grid=np.zeros((100,160),np.int8);grid[:2]=grid[-2:]=100;grid[:,:2]=grid[:,-2:]=100
    goal=[2+2*math.cos(bearing),2+2*math.sin(bearing),bearing]
    return AttendedPointTrial(grid,.05,[0.,0.],goal,timeout=50.,allow_initial_turn=bool(bearing))


def simulate(disturbance=False,bearing=0.,real_turn_response=False):
    c=make(bearing);pose=[2.,2.,0.];v=omega=0.;pending=deque([(0.,0.,0.)]*5);disturbed=False;commands=[];states=[];history=[]
    yaw_pending=deque([0.]*(8 if real_turn_response else 5))
    for i in range(510):
        now=i*.1;history.append((now,list(pose)))
        # Match the executor's 0.6s pose-difference measurement, including its
        # lag during acceleration; the stopping fit uses this measurement.
        before=history[max(0,len(history)-7)];dt=now-before[0]
        linear=math.dist(pose[:2],before[1][:2])/dt if dt else 0.
        angular=wrap(pose[2]-before[1][2])/dt if dt else 0.
        u=c.update(now,pose,np.zeros(c.grid.shape,bool),True,linear,angular);commands.append(u);states.append(c.state)
        if disturbance and not disturbed and c.state=='BRAKING':pose[2]+=.13;disturbed=True
        assert 0<=u[0]<=.95 and u[1]==0 and -.3<=u[2]<=.5
        # Yaw response approximates the observed ~11deg from 0.3 over 2s;
        # input units are not interchangeable with measured robot velocity.
        pending.append(u);delayed=pending.popleft();v+=(delayed[0]*.8-v)*.1/1.0
        yaw_pending.append(u[2]);yaw_command=yaw_pending.popleft()
        gain=(.55 if yaw_command>=0 else .45) if real_turn_response else .35
        omega+=(yaw_command*gain-omega)*.1/(.15 if real_turn_response else .2)
        pose[0]+=v*math.cos(pose[2])*.1;pose[1]+=v*math.sin(pose[2])*.1;pose[2]=wrap(pose[2]+omega*.1)
        if c.state in ('STOPPED','SUCCEEDED'):break
    assert c.state=='SUCCEEDED',(c.state,c.reason,pose)
    assert math.dist(pose[:2],c.goal[:2])<=.2 and abs(wrap(c.goal[2]-pose[2]))<=math.radians(5)
    assert states.index('BRAKING')<states.index('SUCCEEDED') and commands[-1]==(0.,0.,0.)
    if disturbance:assert 'ALIGNING' in states
    if bearing:
        assert states.index('PRETURNING')<states.index('PRETURN_BRAKING')<states.index('DRIVING')
        assert all(u[0]==0 for u,state in zip(commands,states) if state in ('PRETURNING','PRETURN_BRAKING'))
    return {'position_error_m':math.dist(pose[:2],c.goal[:2]),'heading_error_deg':math.degrees(wrap(c.goal[2]-pose[2])),'seconds':i*.1}


def main():
    pairs=PoseTransformPairs(capacity=3)
    assert pairs.push('pose',100,{'at':1.,'paired_joint_position':[1.]}) is None
    paired=pairs.push('transform',100,{'at':1.01})
    assert paired['pose']['at']==1. and paired['transform']['at']==1.01
    # A newer pose cannot overwrite half of the last committed pair, even
    # when its source stamp is 0.2s ahead. Missing halves never refresh it.
    assert pairs.push('pose',200000100,{'at':1.2}) is None
    assert pairs.accepted==100
    assert pairs.push('pose',300000100,{'at':1.3}) is None
    paired=pairs.push('transform',300000100,{'at':1.31})
    assert paired['pose']['at']==1.3 and paired['transform']['at']==1.31
    assert pairs.push('transform',200000100,{'at':1.4}) is None
    assert pairs.accepted==300000100
    identity=np.eye(4)
    assert not pose_step_fault([0.,0.,0.],[.2,0.,0.],0,200000000,identity,identity)[0]
    assert 'velocity' in pose_step_fault([0.,0.,0.],[.2,0.,0.],0,20000000,identity,identity)[0]
    changed=identity.copy();changed[0,3]=.2
    assert 'Map-to-odometry' in pose_step_fault([0.,0.,0.],[.2,0.,0.],0,200000000,identity,changed)[0]
    results={'delayed_stop':simulate(),'settled_heading_correction':simulate(True),
             'left_turn_target':simulate(bearing=math.radians(10)),'right_turn_target':simulate(bearing=math.radians(-10)),
             'left_30deg_target':simulate(bearing=math.radians(30)),'right_30deg_target':simulate(bearing=math.radians(-30)),
             'measured_left_turn_delay':simulate(bearing=math.radians(30),real_turn_response=True),
             'measured_right_turn_delay':simulate(bearing=math.radians(-30),real_turn_response=True)}
    c=make();empty=np.zeros(c.grid.shape,bool);assert c.update(0.,[2.,2.,0.],empty,True)==(0.,0.,0.)
    for i in range(1,13):c.update(i*.1,[2.,2.,0.],empty,True)
    wall=empty.copy();wall[35:46,60:65]=True
    assert c.update(1.3,[2.,2.,0.],wall,True)==(0.,0.,0.) and c.state=='STOPPED'
    assert c.update(1.4,[2.,2.,0.],empty,True)==(0.,0.,0.)
    c=make()
    for i in range(10):assert c.update(i*.1,[2.,2.,0.],wall,True)==(0.,0.,0.)
    assert c.state=='WAITING_FOR_CLEARANCE'
    for i in range(10,19):assert c.update(i*.1,[2.,2.,0.],empty,True)==(0.,0.,0.)
    assert c.state=='WAITING_FOR_CLEARANCE'
    for i in range(19,24):c.update(i*.1,[2.,2.,0.],empty,True)
    assert c.state=='DRIVING'
    c=make();c.update(0.,[2.,2.,0.],empty,True)
    assert c.update(.1,[2.,2.,0.],empty,False)==(0.,0.,0.) and c.state=='STOPPED'
    c=make();c.update(0.,[2.,2.,0.],empty,True)
    assert c.update(.1,[2.,2.3,0.],empty,True)==(0.,0.,0.) and c.state=='STOPPED'
    c=make();c.update(0.,[2.,2.,0.],empty,True)
    assert c.update(1.,[2.,2.,0.],empty,True)==(0.,0.,0.) and c.state=='STOPPED'
    c=make()
    for i in range(100):
        c.update(i*.1,[2.,2.,0.],empty,True)
        if c.state=='STOPPED':break
    assert c.state=='STOPPED' and 'position tolerance' in c.reason
    # No turn response must never lead to forward motion or a successful goal.
    c=make(math.radians(10))
    for i in range(350):
        u=c.update(i*.1,[2.,2.,0.],empty,True)
        assert u[0]==0
        if c.state=='STOPPED':break
    assert c.state=='STOPPED' and 'Initial heading' in c.reason
    c=make(math.radians(10))
    for i in range(13):c.update(i*.1,[2.,2.,0.],empty,True)
    assert c.state=='PRETURNING'
    assert c.update(1.3,[2.,2.,0.],wall,True)==(0.,0.,0.) and c.state=='STOPPED'
    c=make(math.radians(36));assert c.update(0.,[2.,2.,0.],empty,True)==(0.,0.,0.) and c.state=='STOPPED'
    print(json.dumps({'success':True,'results':results,'checks':['delayed_plant_arrival','brake_before_goal',
          'heading_checked_after_rest','higher_obstacle_stops','fault_latched','cross_track_bound','deadline',
          'no_motion_does_not_report_arrival','motion_bounds_use_source_time','map_jump_independently_rejected',
          'clear_corridor_hold_before_start','initial_turn_rest_before_translation','no_turn_no_forward',
          'turning_obstacle_stop','turn_target_angle_bound','exact_source_pose_transform_pair',
          'missing_pair_does_not_refresh_feedback','late_pair_cannot_roll_back_source'],'motion_commands':False}))


if __name__=='__main__':main()
