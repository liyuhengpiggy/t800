"""Analyze passive handpad observations; foot estimates are not contact ground truth."""
import argparse,json,math
from pathlib import Path
import numpy as np


def angle_delta(a,b):return math.atan2(math.sin(a-b),math.cos(a-b))
def mean_angle(values):return math.atan2(sum(math.sin(x) for x in values),sum(math.cos(x) for x in values))


def analyze(rows,quiet_gap_sec=2.):
    if len(rows)<10:raise ValueError('Insufficient paired samples')
    active=[]
    for row in rows:
        pad=row['context'].get('gamepad') or {};on=any(abs(v)>.08 for v in pad.get('analog',[])) or any(pad.get('digital',[]))
        if on:active.append(row['at'])
    groups=[]
    for at in active:
        if not groups or at-groups[-1][-1]>quiet_gap_sec:groups.append([])
        groups[-1].append(at)
    result=[]
    for number,group in enumerate(groups,1):
        start,end=group[0],group[-1]
        next_start=groups[number][0] if number<len(groups) else float('inf')
        before=[r for r in rows if start-1.2<=r['at']<start-.1]
        after=[r for r in rows if end+1.2<=r['at']<min(end+2.4,next_start-.1)]
        during=[r for r in rows if start<=r['at']<=end+.5]
        item={'episode':number,'start_at':start,'end_at':end,'input_duration_sec':end-start,
            'before_samples':len(before),'after_samples':len(after),'stop_observed_by_human':False}
        if len(before)<4 or len(after)<4:item['status']='insufficient_quiet_context';result.append(item);continue
        def yaw(r,key):
            if key=='sensor':
                x,y,z,w=r['sensor_quaternion_xyzw'];return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
            if key=='base':return r['reference']['reference_base']['yaw_rad']
            return r['reference']['reference_feet'][key]['yaw_rad']
        item['yaw_change_deg']={key:math.degrees(angle_delta(mean_angle([yaw(r,key) for r in after]),mean_angle([yaw(r,key) for r in before]))) for key in ('sensor','base','L','R')}
        item['joint_range_deg']={str(j):float(np.ptp([r['joint']['position'][j] for r in during]))*180/math.pi for j in (*range(13),41,42)}
        item['foot_height_range_reference_m']={s:float(np.ptp([r['reference']['reference_feet'][s]['xyz'][2] for r in during])) for s in ('L','R')}
        first=np.median([r['reference']['reference_base']['xyz'][:2] for r in before],axis=0)
        last=np.median([r['reference']['reference_base']['xyz'][:2] for r in after],axis=0)
        item['reference_base_net_translation_m']=float(np.linalg.norm(last-first))
        pads=[r['context'].get('gamepad',{}).get('analog',[]) for r in during]
        width=min(map(len,pads)) if pads else 0
        item['gamepad_peak_abs']=[max(abs(p[i]) for p in pads) for i in range(width)]
        item['status']='reference_estimates_only_no_contact_sensor';result.append(item)
    times=np.array([r['at'] for r in rows]);q=np.array([r['joint']['position'] for r in rows]);maps={r['context'].get('localization',{}).get('value',{}).get('map_version') for r in rows}
    return {'motion_commands':False,'paired_samples':len(rows),'duration_sec':float(times[-1]-times[0]),'max_pose_gap_sec':float(np.max(np.diff(times))),
        'joint_receipt_pair_max_sec':max(r['joint_pair_delta_sec'] for r in rows),
        'joint_zero_source_stamp_fraction':sum(r['joint']['source_stamp_ns']==0 for r in rows)/len(rows),
        'joint_ranges_deg':(np.ptp(q,axis=0)*180/math.pi).tolist(),'map_versions':list(maps),
        'episodes':result,'quiet_gap_sec':quiet_gap_sec,'foot_contact_verified':False,'physical_kinematics_verified':False,
        'limitations':['Joint pairing uses receipt time, not verified hardware synchronization','Reference foot yaw does not prove stance/contact or a physical step','Handpad axes are not ROS command units']}


def main():
    p=argparse.ArgumentParser();p.add_argument('capture',type=Path);p.add_argument('--output',type=Path,required=True);p.add_argument('--plot',action='store_true');a=p.parse_args()
    rows=[json.loads(line) for line in (a.capture/'samples.jsonl').read_text().splitlines() if line.strip()];report=analyze(rows)
    a.output.mkdir(parents=True,exist_ok=False);(a.output/'report.json').write_text(json.dumps(report,indent=2))
    lines=['# 手柄转向只读对照','',f"记录{report['paired_samples']}个成对样本，关节接收配对最大间隔{report['joint_receipt_pair_max_sec']:.4f}秒。脚部姿态仅为未实机标定的参考模型，不等于接触或迈步真值。",'',
        '|输入段|时长|传感器转角|骨盆参考转角|左脚参考转角|右脚参考转角|骨盆净平移|','|---|---:|---:|---:|---:|---:|---:|']
    for e in report['episodes']:
        if 'yaw_change_deg' not in e:lines.append(f"|{e['episode']}|上下文不足||||||");continue
        y=e['yaw_change_deg'];lines.append(f"|{e['episode']}|{e['input_duration_sec']:.2f}s|{y['sensor']:.1f}°|{y['base']:.1f}°|{y['L']:.1f}°|{y['R']:.1f}°|{e['reference_base_net_translation_m']:.3f}m|")
    (a.output/'report.md').write_text('\n'.join(lines),encoding='utf-8')
    if a.plot:
        import matplotlib;matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        t=np.array([r['at']-rows[0]['at'] for r in rows]);fig,axes=plt.subplots(3,1,figsize=(12,8),sharex=True)
        def values(key):
            if key=='sensor':return [math.atan2(2*(r['sensor_quaternion_xyzw'][3]*r['sensor_quaternion_xyzw'][2]+r['sensor_quaternion_xyzw'][0]*r['sensor_quaternion_xyzw'][1]),1-2*(r['sensor_quaternion_xyzw'][1]**2+r['sensor_quaternion_xyzw'][2]**2)) for r in rows]
            return [r['reference']['reference_base']['yaw_rad'] if key=='base' else r['reference']['reference_feet'][key]['yaw_rad'] for r in rows]
        for key,label in [('sensor','Lidar'),('base','Pelvis reference'),('L','Left foot reference'),('R','Right foot reference')]:
            v=np.unwrap(values(key));axes[0].plot(t,(v-v[0])*180/math.pi,label=label)
        for j in (2,8,12):axes[1].plot(t,[r['joint']['position'][j]*180/math.pi for r in rows],label=f'Joint {j}')
        pads=[r['context'].get('gamepad',{}).get('analog',[]) for r in rows];width=min(map(len,pads))
        for j in range(width):
            v=[x[j] for x in pads]
            if max(map(abs,v))>.08:axes[2].plot(t,v,label=f'Pad axis {j}')
        for ax in axes:ax.grid(alpha=.25);ax.legend(loc='best')
        if report['episodes']:
            axes[-1].set_xlim(report['episodes'][0]['start_at']-rows[0]['at']-3,report['episodes'][-1]['end_at']-rows[0]['at']+4)
        axes[0].set_ylabel('Relative yaw (deg)');axes[1].set_ylabel('Joint angle (deg)');axes[2].set_ylabel('Handpad input');axes[2].set_xlabel('Time since capture start (s)')
        fig.suptitle('Passive gait audit - reference kinematics, contact not measured');fig.tight_layout();fig.savefig(a.output/'observation.png',dpi=150);plt.close(fig)
    print(json.dumps(report,ensure_ascii=False),flush=True)


if __name__=='__main__':main()
