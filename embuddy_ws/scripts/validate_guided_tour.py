"""Independent delayed plants and held-out stops; no ROS/hardware interfaces."""
import copy,json,math
from collections import deque
from pathlib import Path
import numpy as np
from gait_feedback import StopEnvelope,TranslationResponse
from guided_point_trial import GuidedPointTrial
from predictive_turn import PredictiveTurn


def simulate(profile,distance,angle=0.,delay=.5,tau=1.,no_step=False,fault=None,pivot_drift=0.,
             position_tolerance=.4,heading_tolerance_deg=15.,goal_heading_deg=None):
    grid=np.zeros((320,320),np.int8);angle=math.radians(angle)
    heading=angle if goal_heading_deg is None else math.radians(goal_heading_deg)
    goal=[8+distance*math.cos(angle),8+distance*math.sin(angle),heading]
    c=GuidedPointTrial(grid,.05,[0,0],goal,route_mode=True,short_goal_trial=True,
        timeout=80,position_tolerance=position_tolerance,heading_tolerance=math.radians(heading_tolerance_deg),
        stopping_profile=profile)
    pose=[8.,8.,0.];linear=angular=0.;pending=deque([(0.,0.,0.)]*round(delay/.1));history=[];commands=[];combined=0;triggered=False;drift=0.
    for i in range(801):
        now=i*.1;history.append(pose.copy());prior=max(0,i-6);dt=(i-prior)*.1
        v=math.dist(pose[:2],history[prior][:2])/dt if dt else 0.
        w=(pose[2]-history[prior][2])/dt if dt else 0.
        obstacles=np.zeros(grid.shape,bool)
        if fault and c.response.confirmed:
            triggered=True
            if fault=='obstacle':
                point=c.curve[len(c.curve)//2];cell=np.floor(point/.05).astype(int);obstacles[cell[1],cell[0]]=True
        u=c.update(now,pose,obstacles,not(triggered and fault=='feedback'),v,w);commands.append(u)
        combined+=u[0]>.1 and abs(u[2])>.02
        pending.append(u);actual=pending.popleft()
        linear+=(actual[0]*.8-linear)*.1/tau
        angular+=(actual[2]*.55-angular)*.1/.3
        if c.state=='PRETURNING' and drift<pivot_drift:
            step=min(.01,pivot_drift-drift);pose[0]+=step;drift+=step
        if not no_step:
            pose[0]+=linear*math.cos(pose[2])*.1;pose[1]+=linear*math.sin(pose[2])*.1
        else:pose[0]=8+.015*math.sin(now*4)
        pose[2]+=angular*.1
        if c.state in ('STOPPED','SUCCEEDED'):break
    assert u==(0.,0.,0.)
    if no_step:
        assert c.state=='STOPPED' and 'No sustained' in c.reason and not c.response.confirmed,(c.state,c.reason)
    elif pivot_drift>.45:assert c.state=='STOPPED' and 'Initial turn translated' in c.reason,(c.state,c.reason)
    elif fault:assert triggered and c.state=='STOPPED',(c.state,c.reason)
    else:
        assert c.state=='SUCCEEDED',(distance,angle,delay,tau,c.state,c.reason,pose,c.motion_diagnostics)
        assert math.dist(pose[:2],goal[:2])<=position_tolerance
        assert abs(math.remainder(pose[2]-heading,math.tau))<=math.radians(heading_tolerance_deg)
        assert max(u[0] for u in commands)==.95
        assert c.response.confirmed
    assert c.update(now+.1,pose,obstacles,True)==(0.,0.,0.)
    return {'distance_m':distance,'angle_deg':math.degrees(angle),'delay_sec':delay,'tau_sec':tau,
        'state':c.state,'reason':c.reason,'position_error_m':math.dist(pose[:2],goal[:2]),
        'heading_error_deg':math.degrees(abs(math.remainder(pose[2]-heading,math.tau))),'combined_ticks':int(combined)}


def check_coast_fallback(profile,inside):
    grid=np.zeros((200,200),np.int8);obs=np.zeros(grid.shape,bool);goal=[5.,3.,0.]
    c=GuidedPointTrial(grid,.05,[0,0],goal,route_mode=True,short_goal_trial=True,
        timeout=80,position_tolerance=.4,stopping_profile=profile)
    for i in range(14):c.update(i*.1,[3.,3.,0.],obs,True)
    c.response.confirmed=True
    u=c.update(1.4,[3.2,3.,0.],obs,True,1.2,0.)
    assert c.state=='COASTING' and c.out_of_model_brake and u[0]==0
    # The speed boundary still zeros forward immediately. After actual rest,
    # only the final observed pose may produce a successful arrival.
    rest=[4.9,3.,0.] if inside else [4.3,3.,0.]
    for i in range(15,80):
        u=c.update(i*.1,rest,obs,True,0.,0.);assert u[0]==0
        if c.state in ('STOPPED','SUCCEEDED'):break
    assert c.state==('SUCCEEDED' if inside else 'STOPPED'),(c.state,c.reason)


def check_sweep(profile):
    grid=np.zeros((200,200),np.int8)
    c=GuidedPointTrial(grid,.05,[0,0],[5.,3.,0.],route_mode=True,timeout=80,stopping_profile=profile)
    c.build_curve([3.,3.,0.]);c.previous_body_xy=(3.,4.)
    walk=np.ones(grid.shape,bool);walk[70,60]=False
    assert not c.curve_clear([3.,3.,0.],walk)


def main():
    profile=json.loads((Path(__file__).resolve().parents[1]/'config/t800pro_stopping_evidence.json').read_text())
    held_out=[]
    for i,row in enumerate(profile['samples']):
        training=copy.deepcopy(profile);training['samples']=[r for j,r in enumerate(profile['samples']) if j!=i]
        model=StopEnvelope(training)
        # A separate constant-input history with the same integrated dose.
        model.record(0.,.95);prediction=model.predict(row['command_dose']/.95,row['speed_m_s'])
        assert prediction['lower_m']<=row['residual_m']<=prediction['upper_m'],(row,prediction)
        held_out.append({'source':row['source'],'error_m':abs(prediction['center_m']-row['residual_m'])})
    response=TranslationResponse()
    for i in range(100):assert not response.update(i*.1,[.04*math.sin(i),0.],0.,.2)
    turn=PredictiveTurn(revalidate_progress=True)
    for i in range(20):turn.update(i*.1,-.8+.03*i,-.3,.2)
    commands=[]
    for i in range(100):commands.append(turn.update(2+i*.1,-.24+.015*math.sin(i*.5),-.075*math.cos(i*.5),.2))
    assert all(abs(value+.3)<1e-6 for value in commands[-20:]) and not turn.response_seen
    results=[simulate(profile,d,a,dly,tau) for d,a,dly,tau in [(1.05,0,.5,1.),(1.2,0,.5,1.),(2.,0,.5,1.),(2.,5,.5,1.),(2.,-5,.5,1.),(2.,0,.8,1.),(2.,0,1.,.8)]]
    results += [simulate(profile,2.,no_step=True),simulate(profile,2.,fault='obstacle'),simulate(profile,2.,fault='feedback')]
    results += [simulate(profile,3.94,-124,pivot_drift=.25),simulate(profile,2.7,69,pivot_drift=.25),
        simulate(profile,3.31,9),simulate(profile,5.05,19),simulate(profile,2.7,69,pivot_drift=.6),
        simulate(profile,3.7,16.5),simulate(profile,3.7,-16.5)]
    check_coast_fallback(profile,True);check_coast_fallback(profile,False);check_sweep(profile)
    model=StopEnvelope(profile);model.record(0.,.95);assert not model.predict(2.,1.5)['supported']
    print(json.dumps({'success':True,'motion_commands':False,'held_out_stops':held_out,'cases':results}))


if __name__=='__main__':main()
