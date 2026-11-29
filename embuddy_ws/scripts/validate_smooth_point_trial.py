"""Delayed feedback/curved motion tests. No robot interfaces."""
import json,math
from collections import deque
import numpy as np
from smooth_point_trial import SmoothPointTrial
from point_follower import wrap
from predictive_turn import PredictiveTurn


def make(degrees=10):
    grid=np.zeros((160,180),np.int8);angle=math.radians(degrees)
    goal=[3+2*math.cos(angle),3+2*math.sin(angle),angle]
    return SmoothPointTrial(grid,.05,[0.,0.],goal,timeout=50.,allow_initial_turn=True)


def simulate(degrees,empirical=False,fault=None,turn_delay=None,turn_gains=None,turn_deadband=False):
    c=make(degrees);pose=[3.,3.,0.];linear=angular=0.;history=[];pending=deque([(0.,0.,0.)]*5)
    yaw_pending=deque([0.]*(round(turn_delay/.1) if turn_delay is not None else (8 if empirical else 5)));combined=0;states=[];commands=[];last_yaw_cmd=0.;faulted=False
    empty=np.zeros(c.grid.shape,bool)
    for i in range(510):
        now=i*.1;history.append(pose.copy());before=max(0,i-6);dt=(i-before)*.1
        measured_linear=math.dist(pose[:2],history[before][:2])/dt if dt else 0.
        measured_angular=wrap(pose[2]-history[before][2])/dt if dt else 0.
        obs=empty.copy()
        if fault and c.state=='CURVING' and measured_linear>.1:
            faulted=True
            if fault=='obstacle':
                point=c.curve[len(c.curve)//2];cell=np.floor(point/.05).astype(int);obs[cell[1],cell[0]]=True
        u=c.update(now,pose,obs,not(faulted and fault=='feedback'),measured_linear,measured_angular)
        if states[-1:] == ['PRETURNING'] and c.state=='CURVING':
            assert abs(measured_angular)<=.05 and c.steering_history
        combined+=u[0]>.1 and abs(u[2])>.02;states.append(c.state);commands.append(u)
        assert 0<=u[0]<=.95 and u[1]==0 and -.3<=u[2]<=.5
        if c.state not in ('STOPPED','SUCCEEDED','COASTING') and states[-2:-1]==[c.state]:assert abs(u[2]-last_yaw_cmd)<=.151
        last_yaw_cmd=u[2]
        pending.append(u);delayed=pending.popleft();linear+=(delayed[0]*.8-linear)*.1
        yaw_pending.append(u[2]);yaw=yaw_pending.popleft()
        if turn_deadband and linear<.05 and abs(yaw)<(.38 if yaw>=0 else .22):yaw=0.
        gain=(turn_gains[0] if yaw>=0 else turn_gains[1]) if turn_gains else ((.55 if yaw>=0 else .45) if empirical else .35)
        angular+=(yaw*gain-angular)*.1/(.15 if empirical else .2)
        pose[0]+=linear*math.cos(pose[2])*.1;pose[1]+=linear*math.sin(pose[2])*.1;pose[2]=wrap(pose[2]+angular*.1)
        if c.state in ('STOPPED','SUCCEEDED'):break
    if fault:
        assert faulted and c.state=='STOPPED' and u==(0.,0.,0.),(c.state,c.reason)
        assert c.update(now+.1,pose,empty,True)==(0.,0.,0.)
    else:
        assert c.state=='SUCCEEDED',(degrees,empirical,c.state,c.reason,pose)
        assert math.dist(pose[:2],c.goal[:2])<=.2 and abs(wrap(c.goal[2]-pose[2]))<=math.radians(5)
        if abs(degrees)==5:assert combined>=10
        if degrees==0:assert not combined
        assert 'PRETURN_BRAKING' not in states
        assert max(u[0] for u in commands)==.95
    return {'degrees':degrees,'empirical_turn_delay':empirical,'outcome':c.state,
        'position_error_m':math.dist(pose[:2],c.goal[:2]),'heading_error_deg':math.degrees(wrap(c.goal[2]-pose[2])),
        'combined_forward_turn_ticks':int(combined),'seconds':now}


def main():
    turn=PredictiveTurn()
    for i in range(80):
        # One sway, then a return to the original heading. A response flag
        # must not stay latched forever and predict imaginary queued turns.
        sway=(i in [10,11,12]);error=-.10 if sway else -.14;omega=-.06 if sway else .002
        value=turn.update(i*.1,error,omega,.08)
        if i>=60:assert value==-.3 and not turn.response_seen
    results=[simulate(angle,empirical) for empirical in [False,True] for angle in [0,5,-5,10,-10,30,-30]]
    # Wider delay/gain envelope exposed by the first combined real trial.
    results.extend(simulate(angle,True,turn_delay=delay,turn_gains=(.65,1.1))
                   for delay in [.8,1.,1.2] for angle in [10,-10])
    results.extend(simulate(angle,True,turn_deadband=True) for angle in [10,-10])
    faults=[simulate(10,True,fault) for fault in ['obstacle','feedback']]
    c=make(30);empty=np.zeros(c.grid.shape,bool)
    for i in range(220):
        u=c.update(i*.1,[3.,3.,0.],empty,True)
        assert u[0]==0
        if c.state=='STOPPED':break
    assert c.state=='STOPPED' and 'initial turn deadline' in c.reason
    c=make(10);c.update(0.,[3.,3.,0.],empty,True)
    c.update(1.,[3.,3.,0.],empty,True);assert c.state=='STOPPED'
    print(json.dumps({'success':True,'motion_commands':False,'results':results,'faults':faults,
        'checks':['same_forward_input_0.95','simultaneous_translation_and_yaw','no_forced_segment_rest',
        'delayed_asymmetric_turn_response','curved_corridor_block_stops','feedback_fault_latched',
        'no_turn_response_never_moves_forward','deadline','strict_final_position_heading_rest','transient_sway_does_not_latch_turn_response']}))


if __name__=='__main__':main()
