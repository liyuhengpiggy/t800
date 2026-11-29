"""Analyze read-only handpad baseline. Receipt-aligned, not braking certification."""
import argparse,collections,json,math
from pathlib import Path
import numpy as np


def intervals(t,active,gap=.25):
    indices=np.where(active)[0]
    if not len(indices):return []
    groups=[];start=last=indices[0]
    for i in indices[1:]:
        if t[i]-t[last]>gap:groups.append((start,last));start=i
        last=i
    groups.append((start,last));return groups


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path);a=p.parse_args()
    data=collections.defaultdict(list)
    with (a.directory/'samples.jsonl').open(encoding='utf-8') as stream:
        for line in stream:
            row=json.loads(line);data[row['key']].append(row)
    def values(key,field):return np.array([r['elapsed'] for r in data[key]]),np.array([r['value'][field] for r in data[key]])
    gt,ga=values('gamepad','analog');rt,rc=values('remote_command','data');pt,pc=values('policy_command','data')
    ot,xyz=values('odom','xyz');_,yaw=values('odom','yaw');yaw=np.unwrap(yaw)
    jt,jp=values('joints','position');ft,fp=values('joint_targets','position')
    def nearest(t,now):return int(np.argmin(abs(t-now)))
    # Symmetric0.6s finite difference suppresses centimeter/millimeter pose jitter.
    speeds=[];turns=[]
    for t in ot:
        lo=nearest(ot,t-.3);hi=nearest(ot,t+.3);dt=ot[hi]-ot[lo]
        speeds.append(float(np.linalg.norm(xyz[hi,:2]-xyz[lo,:2])/dt) if dt>0 else 0.)
        turns.append(float((yaw[hi]-yaw[lo])/dt) if dt>0 else 0.)
    speeds=np.array(speeds);turns=np.array(turns)
    baseline=speeds[ot<min(90.,ot[-1]/3)]
    report={'scope':'Receipt-aligned manual baseline; no physical body calibration or certified stopping distance',
        'recorded_seconds':float(max(r[-1]['elapsed'] for r in data.values())),
        'modes':sorted(set(r['value']['state'] for r in data['mode'])),
        'rows':{k:len(v) for k,v in data.items()},'ros_command_rows':len(data.get('ros_command',[])),
        'remote_command_min':rc.min(0).tolist(),'remote_command_max':rc.max(0).tolist(),
        'policy_command_min':pc.min(0).tolist(),'policy_command_max':pc.max(0).tolist(),
        'positive_forward_output_min':float(rc[rc[:,0]>1e-3,0].min()),
        'baseline_sensor_speed_p95_mps':float(np.percentile(baseline,95)),
        'reference_head_waist_indices':[12,41,42],
        'reference_joint_ranges_rad':{str(i):[float(jp[:,i].min()),float(jp[:,i].max())] for i in [12,41,42]},
        'reference_target_ranges_rad':{str(i):[float(fp[:,i].min()),float(fp[:,i].max())] for i in [12,41,42]},
        'all_joint_stamps_zero':all(r.get('source_ns')==0 for r in data['joints']),
        'forward_trials':[]}
    rawgroups=intervals(gt,ga[:,2]>.08,gap=.5)
    for start,end in intervals(rt,rc[:,0]>.001,gap=.03):
        t0,t1=rt[start],rt[end]
        if t1-t0<.15:continue
        gi=nearest(gt,t0)
        group=next(((s,e) for s,e in rawgroups if gt[s]-.1<=t0<=gt[e]+1.),None)
        if group is None:continue
        s,e=group;release_candidates=np.where((gt>=gt[e])&(np.max(abs(ga[:,2:]),axis=1)<.03))[0]
        release=float(gt[release_candidates[0]]) if len(release_candidates) else None
        zero_candidates=np.where((rt>t1)&(rc[:,0]<=.001))[0]
        zero=float(rt[zero_candidates[0]]) if len(zero_candidates) else None
        row={'raw_start_sec':float(gt[s]),'raw_end_above_008_sec':float(gt[e]),
            'output_start_sec':float(t0),'output_end_sec':float(t1),
            'onset_delay_sec':float(t0-gt[s]),'first_nonzero_forward':float(rc[start,0]),
            'peak_command_mps':float(rc[start:end+1,0].max()),'all_axes_neutral_sec':release,
            'forward_output_zero_sec':zero,'release_to_zero_output_sec':zero-release if zero is not None and release is not None else None}
        i0=nearest(ot,gt[s]);iend=nearest(ot,(zero or t1)+2.)
        section=(ot>=gt[s])&(ot<=(zero or t1)+2.)
        row['sensor_peak_speed_mps']=float(speeds[section].max())
        row['sensor_xy_net_displacement_m']=float(np.linalg.norm(xyz[iend,:2]-xyz[i0,:2]))
        if release is not None and zero is not None:
            next_input_candidates=np.where((gt>release+.1)&(np.max(abs(ga[:,2:]),axis=1)>.08))[0]
            next_input=float(gt[next_input_candidates[0]]) if len(next_input_candidates) else float(ot[-1])
            # Accept a rest window only before the next handpad action.
            settled=None
            for index in np.where((ot>release)&(ot<min(release+5.,next_input-.3)))[0]:
                window=(ot>=ot[index])&(ot<=ot[index]+.7)
                if window.sum()>=6 and ot[window][-1]-ot[index]>=.55 and np.max(speeds[window])<.035 and np.max(abs(turns[window]))<.05:
                    settled=index;break
            if settled is not None:
                rindex=nearest(ot,release);zindex=nearest(ot,zero)
                row.update(sensor_rest_sec=float(ot[settled]),release_to_sensor_rest_sec=float(ot[settled]-release),
                    sensor_net_after_release_m=float(np.linalg.norm(xyz[settled,:2]-xyz[rindex,:2])),
                    sensor_net_after_zero_output_m=float(np.linalg.norm(xyz[settled,:2]-xyz[zindex,:2])))
        report['forward_trials'].append(row)
    (a.directory/'analysis.json').write_text(json.dumps(report,indent=2,ensure_ascii=False),encoding='utf-8')
    print(json.dumps(report,indent=2,ensure_ascii=False))
    try:import matplotlib;matplotlib.use('Agg');import matplotlib.pyplot as plt
    except ImportError:return
    active=np.where(np.max(abs(ga),axis=1)>.08)[0]
    lo=max(0.,float(gt[active[0]])-3);hi=float(gt[active[-1]])+7
    fig,axes=plt.subplots(5,1,figsize=(13,12),sharex=True,constrained_layout=True)
    axes[0].plot(gt,ga[:,2],label='Handpad forward axis');axes[0].plot(gt,ga[:,5],label='Handpad yaw axis',alpha=.6);axes[0].set_ylabel('Axis');axes[0].legend(loc='upper right')
    axes[1].plot(rt,rc[:,0],label='Factory forward command');axes[1].plot(pt,pc[:,0]/2.,'--',label='Policy vx / configured obs scale 2',alpha=.7);axes[1].axhline(.2,color='red',linestyle=':',label='Observed output threshold ~0.2');axes[1].set_ylabel('Command (m/s)');axes[1].legend(loc='upper right')
    axes[2].plot(ot,speeds,label='Sensor XY speed (0.6s difference)');axes[2].set_ylabel('Sensor speed (m/s)');axes[2].legend(loc='upper right')
    axes[3].plot(rt,rc[:,2],label='Factory yaw command');axes[3].plot(ot,turns,label='Sensor yaw rate (0.6s difference)',alpha=.7);axes[3].set_ylabel('rad/s');axes[3].legend(loc='upper right')
    for i,name in [(12,'Waist yaw'),(41,'Head pitch'),(42,'Head yaw')]:axes[4].plot(jt,np.rad2deg(jp[:,i]),label=name)
    axes[4].set_ylabel('Joint angle (deg)');axes[4].set_xlabel('Seconds after recording started');axes[4].legend(loc='upper right')
    for ax in axes:ax.set_xlim(lo,hi);ax.grid(alpha=.2)
    fig.suptitle('T800 Pro manual-control baseline | receipt-aligned observations')
    fig.savefig(a.directory/'manual_baseline.png',dpi=140);plt.close(fig)


if __name__=='__main__':main()
