"""Closed-loop software test: arrival, heading, obstacle stop and stale faults."""
import json,math
import numpy as np
from point_follower import PointFollower,wrap


def make():
    grid=np.zeros((100,160),np.int8);grid[:2]=grid[-2:]=100;grid[:,:2]=grid[:,-2:]=100
    return PointFollower(grid,.05,[0.,0.],[2.5,2.,math.pi/2],timeout=60)


def main():
    c=make();pose=[1.5,2.,0.];last=(0.,0.,0.)
    for i in range(700):
        v=c.update(i*.1,pose,np.zeros(c.grid.shape,bool),True,last[0],last[2]);last=v
        pose[0]+=v[0]*math.cos(pose[2])*.1;pose[1]+=v[0]*math.sin(pose[2])*.1;pose[2]=wrap(pose[2]+v[2]*.1)
        assert 0<=v[0]<=.12 and v[1]==0 and abs(v[2])<=.3
        if c.state=='SUCCEEDED':break
    assert c.state=='SUCCEEDED',(c.state,c.reason,pose)
    assert math.dist(pose[:2],c.goal[:2])<=.08 and abs(wrap(pose[2]-c.goal[2]))<=.06
    c=make();empty=np.zeros(c.grid.shape,bool);c.update(0.,[1.5,2.,0.],empty,True)
    assert c.update(.1,[1.5,2.,0.],empty,False)==(0.,0.,0.)
    assert c.update(.2,[1.5,2.,0.],empty,True)==(0.,0.,0.) and c.state=='STOPPED'
    c=make();wall=empty.copy();wall[:,40:42]=True
    assert c.update(0.,[1.5,2.,0.],wall,True)==(0.,0.,0.) and c.state=='BLOCKED'
    assert c.update(.1,[1.5,2.,0.],empty,True)[0]>0
    c=make();c.grid[30:50,20:40]=-1
    assert c.update(0.,[1.5,2.,0.],empty,True)==(0.,0.,0.) and c.state=='STOPPED'
    c=make();c.update(0.,[1.5,2.,0.],empty,True)
    assert c.update(1.,[1.5,2.,0.],empty,True)==(0.,0.,0.) and c.state=='STOPPED'
    print(json.dumps({'success':True,'checks':['body_position_and_final_heading','observed_rest_hold','bounded_forward_only','fault_latched','blocked_wait_and_replan','unknown_start_refused','controller_deadline'],'motion_commands':False}))


if __name__=='__main__':main()
