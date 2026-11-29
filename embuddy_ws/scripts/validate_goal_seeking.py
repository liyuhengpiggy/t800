"""Delayed-plant, lateral disturbance, recorded-feedback and safety checks."""
import argparse,json,math
from collections import deque
from pathlib import Path
import numpy as np
from goal_seeking_point import GoalSeekingPoint,sampled_polyline
from route_path import resample
from continuous_route import ContinuousRoute
from point_follower import wrap
import validate_guided_tour as baseline


def disturbed(profile,offset):
    grid=np.zeros((280,280),np.int8);obs=np.zeros(grid.shape,bool);goal=[7.,5.,0.]
    c=GoalSeekingPoint(grid,.05,[0,0],goal,route_mode=True,timeout=90,
        short_goal_trial=True,position_tolerance=.4,heading_tolerance=math.radians(15),stopping_profile=profile)
    pose=[3.,5.,0.];v=w=0.;pending=deque([(0.,0.,0.)]*5);history=[];moved=0.;commands=[];max_offset=0.
    for i in range(901):
        now=i*.1;history.append(pose.copy());k=max(0,i-6);dt=(i-k)*.1
        mv=math.dist(pose[:2],history[k][:2])/dt if dt else 0.;mw=wrap(pose[2]-history[k][2])/dt if dt else 0.
        u=c.update(now,pose,obs,True,mv,mw);commands.append((c.state,u))
        pending.append(u);actual=pending.popleft();v+=(actual[0]*.8-v)*.1;w+=(actual[2]*.55-w)*.1/.3
        if 3.4<pose[0]<4.3 and moved<abs(offset):
            drift=min(.035,abs(offset)-moved);pose[1]+=math.copysign(drift,offset);moved+=drift
        pose[0]+=v*math.cos(pose[2])*.1;pose[1]+=v*math.sin(pose[2])*.1;pose[2]+=w*.1
        max_offset=max(max_offset,abs(pose[1]-5.))
        if c.state in ('STOPPED','SUCCEEDED'):break
    assert max_offset>.25,(max_offset,c.reason)
    assert c.state=='SUCCEEDED',(offset,c.state,c.reason,pose)
    assert math.dist(pose[:2],goal[:2])<=.4
    braking=next(i for i,(state,_) in enumerate(commands) if state=='COASTING')
    moving=next(i for i,(_,u) in enumerate(commands) if u[0]>0)
    assert all(u[0]>0 for _,u in commands[moving:braking])
    assert all(u[0]==0 for _,u in commands[braking:])
    assert all(u==(0.,0.,0.) for state,u in commands[braking:] if state=='COASTING')
    return {'disturbance_m':offset,'max_reference_line_error_m':max_offset,'outcome':c.state,'final_error_m':math.dist(pose[:2],goal[:2])}


def safety(profile):
    grid=np.zeros((200,200),np.int8);obs=np.zeros(grid.shape,bool)
    c=GoalSeekingPoint(grid,.05,[0,0],[5.,3.,0.],route_mode=True,timeout=80,position_tolerance=.4,stopping_profile=profile)
    for i in range(15):c.update(i*.1,[3.,3.,0.],obs,True)
    # A new obstacle intersects the future stopping tube, while body is clear.
    obs[60,82]=True
    u=c.update(1.5,[3.,3.,0.],obs,True,.2,0.)
    assert u[0]==0 and c.state in ('COASTING','STOPPED'),(c.state,c.reason,u)
    assert 'blocked' in c.coast_reason or 'blocked' in c.reason
    assert c.update(1.6,[3.,3.,0.],obs,False)==(0.,0.,0.) and c.state=='STOPPED'
    # Reject an unsafe start even if a detour to the goal exists.
    c=GoalSeekingPoint(grid,.05,[0,0],[5.,3.,0.],route_mode=True,timeout=80,position_tolerance=.4,stopping_profile=profile)
    for i in range(20):
        u=c.update(i*.1,[3.,3.,0.],obs,True)
        if c.state=='STOPPED':break
    assert c.state=='STOPPED' and c.command_on_at is None and u==(0.,0.,0.)
    # Coarse-turn handoff must not leak the larger pivot command into walking.
    c=GoalSeekingPoint(grid,.05,[0,0],[5.,3.,0.],route_mode=True,timeout=80,position_tolerance=.4,stopping_profile=profile)
    for i in range(11):c.update(i*.1,[3.,3.,0.],np.zeros(grid.shape,bool),True)
    c.state='PRETURNING'
    def pivot(*args):
        c.turn.diagnostics={'predicted_remaining_error_rad':0.};return .5
    c.turn_command=pivot
    u=c.update(1.1,[3.,3.,0.],np.zeros(grid.shape,bool),True)
    assert c.state=='CURVING' and abs(u[2])<=.3
    return {'future_obstacle_zero':True,'invalid_feedback_zero':True,'unsafe_start_refused':True,'walking_yaw_limit_at_handoff':True}


def replay(profile,file):
    r=json.loads(Path(file).read_text());grid=np.zeros((600,600),np.int8);obs=np.zeros(grid.shape,bool)
    c=GoalSeekingPoint(grid,.05,[-10,-10],r['goal'],route_mode=True,timeout=120,
        position_tolerance=.4,heading_tolerance=math.radians(15),stopping_profile=profile)
    old_cut=r['recovery_events'][0]['at'];after=[]
    for e in r['events']:
        c.observe_leg_feedback(e['at'],e['paired_joint_positions'],e['body_pose'][2])
        u=c.update(e['at'],e['body_pose'],obs,True,e['measured_linear'],e['measured_angular'])
        assert 'cross-track limit' not in c.reason and 'heading limit' not in c.reason
        if e['at']>=old_cut:after.append(u)
    assert any(u[0]>.1 for u in after),(c.state,c.reason)
    return {'recorded_feedback_samples':len(r['events']),'continues_after_old_cross_track_cut':True,
        'scope':'Counterfactual control on frozen feedback in an empty grid; not a predicted physical outcome'}


def arrival_replay(profile,file):
    report=json.loads(Path(file).read_text())
    assert report['reason']=='Stopped outside position tolerance: Predicted stop reaches arrival region'
    policy=report['arrival_policy']
    grid=np.zeros((600,600),np.int8);obs=np.zeros(grid.shape,bool)
    c=GoalSeekingPoint(grid,.05,[-10,-10],report['goal'],route_mode=True,timeout=80,
        position_tolerance=policy['position_tolerance_m'],
        heading_tolerance=policy['yaw_tolerance_rad'],hold_sec=policy['hold_sec'],
        stopping_profile=profile)
    # Feed the recorded entry geometry so this replay isolates the braking change.
    # The revised entry turn is exercised by the narrow-tolerance simulations.
    c.entry_heading_limit=math.radians(25)
    old_cut=next(e['at'] for e in report['events'] if e['state']=='COASTING')
    for e in report['events']:
        now=e['at']
        c.observe_leg_feedback(now,e['paired_joint_positions'],e['body_pose'][2])
        command=c.update(now,e['body_pose'],obs,True,e['measured_linear'],e['measured_angular'])
        if now==old_cut:
            # This recording reflects the previous physical response. Validate
            # the decision here; the plant simulations exercise actual arrival.
            assert c.state=='CURVING' and command[0]>0,c.goal_diagnostics
            error=c.goal_diagnostics['predicted_stop_error_m']
            assert error>c.position_tolerance
            assert c.stop_prediction['upper_m']>c.stop_prediction['nominal_m']
            return {'at_legacy_cut_error_m':error,'continues_at_legacy_cut':True,
                'scope':'Counterfactual command selection from recorded poses; no plant response to the changed commands'}
    raise AssertionError('Missing recorded braking frame')


def turn_handoff_replay(profile,file):
    from navigation_geometry import clearance_grid

    report=json.loads(Path(file).read_text())
    assert 'Stopping corridor blocked' in report['reason']
    cut=next(e for e in report['events'] if e['state']=='COASTING')
    assert not cut['motion_response']['translation_confirmed']
    arrival=report['arrival_policy']
    origin=np.array([-10.,-10.]); res=.05
    grid=np.zeros((600,600),np.int8);obs=np.zeros(grid.shape,bool)
    # Static occupied cell nearest the recorded failed stopping sweep.
    i,j=np.floor((np.array([7.975,.075])-origin)/res).astype(int)
    grid[j,i]=100
    c=GoalSeekingPoint(grid,res,origin,report['goal'],route_mode=True,timeout=80,
        position_tolerance=arrival['position_tolerance_m'],
        heading_tolerance=arrival['yaw_tolerance_rad'],hold_sec=arrival['hold_sec'],
        stopping_profile=profile)
    # Reuse the pose history at the real handoff. Changing the launch turn in
    # the full controller cannot change the yaw or step timing in a frozen trace.
    for e in report['events']:
        c._feedback(e['at'],e['body_pose'])
        if e['at']==cut['at']:
            break
    pose=cut['body_pose']
    walk=clearance_grid(grid,obs,res,c.radius+res*.71)
    angular=cut['measured_angular']
    prediction=cut['motion_response']['stop']
    args=(pose,walk,prediction,cut['measured_linear'],angular,cut['turn_control']['command'])
    assert c._stop_sweep(*args)
    assert c.goal_diagnostics['startup_yaw_reversal']
    observed_turn_sec=c.goal_diagnostics['observed_turn_sweep_sec']
    history=c.position_history
    # Sustained rotation and missing feedback both require the full measured-turn sweep.
    c.position_history=deque((at,xy,wrap(pose[2]+(at-cut['at'])*angular)) for at,xy,_ in history)
    assert not c._stop_sweep(*args)
    assert not c.goal_diagnostics['startup_yaw_reversal']
    c.position_history=deque([history[-1]])
    assert not c._stop_sweep(*args)
    c.position_history=history

    # An obstacle directly ahead must still block the whole stopping distance.
    front=np.asarray(pose[:2])+.9*np.array([math.cos(pose[2]),math.sin(pose[2])])
    i,j=np.floor((front-origin)/res).astype(int)
    obs[j,i]=True
    blocked_walk=clearance_grid(grid,obs,res,c.radius+res*.71)
    assert c._clear([pose[:2],pose[:2]],blocked_walk)
    assert not c._stop_sweep(pose,blocked_walk,*args[2:])
    return {'stopping_sweep_clear_at_legacy_cut':True,'observed_turn_sweep_sec':observed_turn_sec,
        'sustained_rotation_still_blocks':True,'unknown_rotation_still_blocks':True,
        'obstacle_ahead_still_blocks':True,
        'scope':'Frozen live feedback with the recorded obstructing map cell'}

def station_leg_replay(profile, file, map_directory):
    from navigation_policy import load_navigation_grid, load_policy

    report=json.loads(Path(file).read_text())
    cut=next(e for e in report['recovery_events'] if 'cross-track limit' in e['reason'])
    index=cut['index']
    point=report['points'][index-1]
    policy=report['arrival_policy']
    bundle=json.loads((map_directory/'map_bundle.json').read_text())
    assert bundle['map_version']==report['map_version']
    config,grid,_=load_navigation_grid(map_directory,bundle,load_policy())
    obs=np.zeros(grid.shape,bool)
    c=GoalSeekingPoint(grid,config['resolution'],config['origin'],[point[k] for k in ('x','y','yaw')],
        route_mode=True,timeout=120,position_tolerance=policy['position_tolerance_m'],
        heading_tolerance=policy['yaw_tolerance_rad'],hold_sec=policy['hold_sec'],
        stopping_profile=profile)
    for e in report['events']:
        if e.get('target_index')!=index:
            continue
        c.observe_leg_feedback(e['at'],e['paired_joint_positions'],e['body_pose'][2])
        u=c.update(e['at'],e['body_pose'],obs,True,e['measured_linear'],e['measured_angular'])
        if e['at']==cut['at']:
            assert c.state=='CURVING' and u[0]>0 and c.blocked_point is None,(c.state,c.reason,c.coast_reason)
            return {'station':point['id'],'continues_at_legacy_cross_track_stop':True,
                'forward_command':u[0],'yaw_command':u[2],
                'scope':'Frozen pose feedback on the actual saved static map'}
    raise AssertionError('Missing recorded cut frame')

def check_arrival_replan(profile):
    grid=np.zeros((160,160),np.int8)
    obs=np.zeros(grid.shape,bool)
    target={'id':1,'x':4.,'y':3.,'yaw':0.}
    policy={'position_tolerance_m':.2,'yaw_tolerance_rad':math.radians(10),'hold_sec':1.5}

    def stopped_route(remaining, reason, retries=0):
        c=ContinuousRoute(grid,.05,[0,0],[target],policy,radius=.45,timeout=100,
            stopping_profile=profile,point_controller=GoalSeekingPoint)
        pose=[4.-remaining,3.,0.]
        child=c.child
        child.stop(reason)
        child.coast_reason='Predicted stop reaches arrival region'
        c.retries=retries
        assert c.update(12.,pose,obs,True,0.,0.)==(0.,0.,0.)
        return c,child

    normal='Stopped outside position tolerance: Predicted stop reaches arrival region'
    c,old=stopped_route(1.3,normal)
    assert c.child is not old and c.retries==1 and c.index==0 and not c.arrival_events
    assert c.recovery_events[-1]['remaining_m']>=1. and c.state=='IDLE'
    for remaining,reason,retries in [(.87,normal,0),(1.3,normal,1),
                                     (1.3,'Goal stopping corridor blocked during coast',0)]:
        c,old=stopped_route(remaining,reason,retries)
        assert c.child is old and c.state=='STOPPED' and not c.recovery_events
    return {'replans_same_station_once_in_measured_range':True,
        'no_restart_after_clearance_stop':True,'unsupported_short_distance_latched':True}


def route(profile):
    grid=np.zeros((300,300),np.int8);obs=np.zeros(grid.shape,bool)
    points=[dict(id=2,x=5.,y=5.,yaw=.2),dict(id=3,x=7.,y=6.,yaw=.5)]
    c=ContinuousRoute(grid,.05,[0,0],points,dict(position_tolerance_m=.4,yaw_tolerance_rad=math.radians(15),hold_sec=1.5),
        radius=.45,timeout=120,stopping_profile=profile,point_controller=GoalSeekingPoint)
    pose=[3.,5.,0.];v=w=0.;pending=deque([(0.,0.,0.)]*5);history=[]
    for i in range(2000):
        now=i*.1;history.append(pose.copy());k=max(0,i-6);dt=(i-k)*.1
        mv=math.dist(pose[:2],history[k][:2])/dt if dt else 0.;mw=wrap(pose[2]-history[k][2])/dt if dt else 0.
        u=c.update(now,pose,obs,True,mv,mw);pending.append(u);actual=pending.popleft()
        v+=(actual[0]*.8-v)*.1;w+=(actual[2]*.55-w)*.1/.3
        pose[0]+=v*math.cos(pose[2])*.1;pose[1]+=v*math.sin(pose[2])*.1;pose[2]+=w*.1
        if c.state in ('STOPPED','SUCCEEDED'):break
    assert c.state=='SUCCEEDED',(c.state,c.reason,pose)
    assert [e['point_id'] for e in c.arrival_events]==[2,3]
    return c.arrival_events


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--replay')
    p.add_argument('--startup-replay')
    p.add_argument('--arrival-replay')
    p.add_argument('--turn-handoff-replay')
    p.add_argument('--station-leg-replay',nargs=2,type=Path,metavar=('REPORT','MAP'))
    a=p.parse_args()
    profile=json.loads((Path(__file__).resolve().parents[1]/'config/t800pro_stopping_evidence.json').read_text())
    rng=np.random.default_rng(810)
    for n in (2,3,50,150):
        for _ in range(15):
            points=np.cumsum(rng.normal(0,.1,(n,2)),axis=0)
            old=resample(points,.05);new=sampled_polyline(points,.05)
            assert old.shape==new.shape and np.allclose(old,new,rtol=0,atol=1e-12)
            assert np.array_equal(np.floor(old/.05),np.floor(new/.05))
    baseline.GuidedPointTrial=GoalSeekingPoint
    cases=[baseline.simulate(profile,d,angle,delay,tau) for d,angle,delay,tau in
        [(1.2,0,.5,1.),(2.,0,.5,1.),(2.,30,.5,1.),(2.,-30,.5,1.),(2.,0,.8,1.),(2.,0,1.,.8),(3.94,-124,.5,1.),(4.13,150,.5,1.),(5.05,19,.5,1.)]]
    cases+=[baseline.simulate(profile,2.,no_step=True),baseline.simulate(profile,2.,fault='feedback'),baseline.simulate(profile,2.,fault='obstacle')]
    narrow_cases=[baseline.simulate(profile,distance,angle,position_tolerance=.2,heading_tolerance_deg=10.)
        for distance,angle in [(1.2,0),(1.72,-32),(1.72,32),(2.,0),(2.,30),(2.,-30),(3.5,-15),(3.5,15)]]
    baseline.check_coast_fallback(profile,True);baseline.check_coast_fallback(profile,False)
    report={'success':True,'motion_commands':False,'cases':cases,'disturbances':[disturbed(profile,.4),disturbed(profile,-.4)],'safety':safety(profile),'route':route(profile)}
    report['narrow_cases']=narrow_cases
    report['arrival_replan']=check_arrival_replan(profile)
    report['station_approach_cases']=[
        baseline.simulate(profile,2.39,-65.,delay=delay,position_tolerance=.2,heading_tolerance_deg=10.,goal_heading_deg=-125.5)
        for delay in (.5,.7)
    ]
    if a.station_leg_replay:report['station_leg_replay']=station_leg_replay(profile,*a.station_leg_replay)
    if a.replay:report['replay']=replay(profile,a.replay)
    if a.arrival_replay:report['arrival_replay']=arrival_replay(profile,a.arrival_replay)
    if a.turn_handoff_replay:report['turn_handoff_replay']=turn_handoff_replay(profile,a.turn_handoff_replay)
    if a.startup_replay:
        from navigation_geometry import clearance_grid
        r=json.loads(Path(a.startup_replay).read_text());last=r['events'][-1];grid=np.zeros((600,600),np.int8);origin=np.array([-10.,-10.]);res=.05
        cell=np.floor((np.array([7.825,.125])-origin)/res).astype(int);grid[cell[1],cell[0]]=100
        walk=clearance_grid(grid,np.zeros(grid.shape,bool),res,.45+res*.71)
        c=GoalSeekingPoint(grid,res,origin,r['goal'],route_mode=True,timeout=80,position_tolerance=.4,stopping_profile=profile)
        for e in r['events']:c._feedback(e['at'],e['body_pose'])
        assert c.course is not None and not c.course_persistent
        prediction={'upper_m':last['motion_response']['goal_convergence']['stop_upper_m']}
        args=(last['body_pose'],walk,prediction,last['measured_linear'],last['measured_angular'],last['turn_control']['command'])
        assert c._stop_sweep(*args)
        c.course_persistent=True
        assert not c._stop_sweep(*args),'Persistent lateral drift must retain full stopping clearance'
        report['startup_replay']={'transient_course_not_extrapolated_as_constant_heading':True,'persistent_course_remains_blocked':True,
            'scope':'Recorded feedback with one isolated known static cell; not a physical rollout or proof the complete corridor is safe'}
    print(json.dumps(report))


if __name__=='__main__':main()
