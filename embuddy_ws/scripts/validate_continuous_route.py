"""Delayed-plant route and bounded recovery tests, without ROS or hardware."""
import json,math
from collections import deque
from pathlib import Path
import numpy as np
from continuous_route import ContinuousRoute,PursuitTourPoint
import validate_guided_tour as regression


def mission(profile,inject=None):
    grid=np.zeros((340,340),np.int8);obs=np.zeros(grid.shape,bool)
    points=[dict(id=i+2,x=x,y=y,yaw=yaw) for i,(x,y,yaw) in enumerate([(10.,8.,.2),(13.,8.5,.4),(13.5,12.,1.4)])]
    c=ContinuousRoute(grid,.05,[0,0],points,dict(position_tolerance_m=.4,yaw_tolerance_rad=math.radians(15),hold_sec=1.5),radius=.45,timeout=120,stopping_profile=profile)
    pose=[8.,8.,0.];v=w=0.;pending=deque([(0.,0.,0.)]*5);history=[];injected=False;restart_after_rest=False;recovery_zero=[]
    for i in range(4000):
        now=i*.1;history.append(pose.copy());k=max(0,i-6);dt=(i-k)*.1
        mv=math.dist(pose[:2],history[k][:2])/dt if dt else 0.;mw=(pose[2]-history[k][2])/dt if dt else 0.
        if inject and not injected and c.index==1 and c.child.response.confirmed:
            c.child.stop('Curved trial cross-track limit exceeded');injected=True
        healthy=not(inject=='feedback' and injected)
        before=c.state;u=c.update(now,pose,obs,healthy,mv,mw)
        if c.state=='RECOVERY_SETTLING':recovery_zero.append(u);assert u==(0.,0.,0.)
        if before=='RECOVERY_SETTLING' and c.state=='IDLE':
            assert mv<.035 and abs(mw)<.05;restart_after_rest=True
        pending.append(u);actual=pending.popleft();v+=(actual[0]*.8-v)*.1;w+=(actual[2]*.55-w)*.1/.3
        pose[0]+=v*math.cos(pose[2])*.1;pose[1]+=v*math.sin(pose[2])*.1;pose[2]+=w*.1
        if c.state in ('STOPPED','SUCCEEDED'):break
    if inject=='feedback':assert c.state=='STOPPED' and len(c.arrival_events)==1
    else:
        assert c.state=='SUCCEEDED',(c.state,c.reason,pose,c.index,c.recovery_events)
        assert [e['point_id'] for e in c.arrival_events]==[2,3,4]
        assert all(e['final_error']['position_m']<=.4 and abs(e['final_error']['heading_rad'])<=math.radians(15) for e in c.arrival_events)
        if inject:assert injected and restart_after_rest and len(recovery_zero)>=30 and len(c.recovery_events)==1
    assert c.update(now+.1,pose,obs,True)==(0.,0.,0.)
    return {'state':c.state,'arrivals':c.arrival_events,'recoveries':c.recovery_events}


def main():
    profile=json.loads((Path(__file__).resolve().parents[1]/'config/t800pro_stopping_evidence.json').read_text())
    regression.GuidedPointTrial=PursuitTourPoint
    regression.main()
    results=[mission(profile),mission(profile,'tracking'),mission(profile,'feedback')]
    print(json.dumps({'success':True,'motion_commands':False,'continuous_route_cases':results}))


if __name__=='__main__':main()
