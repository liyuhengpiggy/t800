"""Read-only handpad turn comparison, in one recorder receipt clock domain."""
import argparse,collections,json,math
from pathlib import Path
import numpy as np


def groups(t,active,gap=.08):
    ids=np.flatnonzero(active)
    if not len(ids):return []
    result=[];start=last=int(ids[0])
    for index in ids[1:]:
        index=int(index)
        if t[index]-t[last]>gap:result.append((start,last));start=index
        last=index
    result.append((start,last));return result


def main():
    parser=argparse.ArgumentParser();parser.add_argument('directory',type=Path);args=parser.parse_args()
    data=collections.defaultdict(list)
    with (args.directory/'samples.jsonl').open(encoding='utf-8') as stream:
        for line in stream:
            row=json.loads(line);data[row['key']].append(row)
    def array(key,field):return np.array([r['elapsed'] for r in data[key]]),np.array([r['value'][field] for r in data[key]])
    rt,remote=array('remote_command','data');ot,yaw=array('odom','yaw');gt,pad=array('gamepad','analog')
    assert len(rt) and len(ot) and len(gt),'Missing baseline streams'
    yaw=np.unwrap(yaw)
    intervals=[]
    for direction,sign in [('left',1),('right',-1)]:
        for start,end in groups(rt,sign*remote[:,2]>.02):
            if rt[end]-rt[start]>=.15:intervals.append((float(rt[start]),float(rt[end]),direction,sign,start,end))
    intervals.sort();trials=[]
    for index,(start,end,direction,sign,lo,hi) in enumerate(intervals):
        observed_end=min(end+2.,intervals[index+1][0]-.1 if index+1<len(intervals) else float(ot[-1]))
        begin=int(np.argmin(abs(ot-(start-.2))));last=int(np.argmin(abs(ot-observed_end)))
        section=(gt>=start-.5)&(gt<=end)
        trials.append({'direction':direction,'output_start_sec':start,'output_end_sec':end,
                       'output_duration_sec':end-start,'factory_peak_yaw_radps':float(sign*np.max(sign*remote[lo:hi+1,2])),
                       'sensor_yaw_change_deg':float(np.rad2deg(yaw[last]-yaw[begin])),
                       'sensor_observation_end_sec':float(ot[last]),
                       'handpad_axis_abs_peak':np.max(np.abs(pad[section]),axis=0).tolist() if section.any() else []})
    report={'scope':'Recorder receipt-aligned sensor yaw; not body calibration or certified braking',
            'recorded_seconds':float(max(r[-1]['elapsed'] for r in data.values() if r)),
            'modes':sorted(set(r['value']['state'] for r in data['mode'])),
            'ros_command_rows':len(data.get('ros_command',[])),
            'factory_yaw_range_radps':[float(remote[:,2].min()),float(remote[:,2].max())],
            'trials':trials,'motion_commands':False}
    for key in ('joints','joint_targets'):
        _,positions=array(key,'position')
        if len(positions) and positions.shape[1]==43:
            report[key+'_head_waist_max_abs_rad']=np.max(abs(positions[:,[12,41,42]]),axis=0).tolist()
    (args.directory/'turn_analysis.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
