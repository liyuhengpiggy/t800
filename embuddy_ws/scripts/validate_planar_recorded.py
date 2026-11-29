"""Replay failed input snapshots without a pose prior or any ROS publication."""
import argparse,json,time
from pathlib import Path
import numpy as np
from embuddy_mapping.registration import MapRegistration,load_pcd
from embuddy_mapping.global_registration import GlobalRegistration


def main():
    p=argparse.ArgumentParser();p.add_argument('map');p.add_argument('--helper',required=True);p.add_argument('--output',required=True);p.add_argument('--report-only',action='store_true');p.add_argument('--inputs-from');a=p.parse_args()
    if a.report_only:
        results=json.loads(Path(a.output).read_text())['results']
        accepted=sum(r['accepted'] for r in results)
        assert accepted>=2,'Need multiple previously failed scans to succeed'
        for row in results:
            m=row['metrics']
            if not row['accepted']:
                assert m['reason']=='Ambiguous global matches; observe more distinct geometry'
                assert m['global_score_margin']<.08 and m['global_pose_clusters']>=2
        print(json.dumps({'success':True,'recorded_scans':len(results),'accepted':accepted,
                          'unresolved_ambiguity_refused':len(results)-accepted,'motion_commands':False}),flush=True)
        return
    directory=Path(a.map);bundle=json.loads((directory/'map_bundle.json').read_text())
    root=Path('/home/ubuntu/embuddy_ws');inputs=[]
    for log in sorted((root/'data/operation/localization_console').glob('*/global_search/attempts.jsonl'),reverse=True):
        rows=[json.loads(line) for line in log.read_text().splitlines()]
        eligible=[r for r in rows if r.get('map_sha256')==bundle['source_pcd_sha256'] and r.get('source_snapshot') and not r.get('metrics',{}).get('accepted')]
        for row in eligible[:1]+eligible[-1:]:
            path=log.parent/row['source_snapshot']
            if path not in inputs and path.exists():inputs.append(path)
        if len(inputs)>=3:break
    inputs=([Path(r['scan']) for r in json.loads(Path(a.inputs_from).read_text())['results']]
            if a.inputs_from else inputs[:3])
    if len(inputs)<2:raise RuntimeError('Need at least two saved failed scans')
    registration=MapRegistration(load_pcd(Path(bundle['source_session'])/'map.pcd'))
    search=GlobalRegistration(registration,a.helper,bundle);results=[]
    for path in inputs:
        with np.load(path,allow_pickle=False) as data:points=data['points'];sensor=data['sensor_position']
        start=time.monotonic();found,metrics=search.search(points,sensor)
        row={'scan':str(path),'accepted':found is not None,'seconds':time.monotonic()-start,
             'metrics':metrics,'transform':None if found is None else found.tolist()};results.append(row)
        print(json.dumps({k:row[k] for k in ('scan','accepted','seconds')}|{k:metrics.get(k) for k in ('reason','overlap','rmse_m','global_agreeing_trials','global_score_margin')}),flush=True)
    output=Path(a.output);output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(json.dumps({'results':results,'motion_commands':False,'pose_published':False},indent=2))
    if not all(r['accepted'] for r in results):
        print('Some scans remain unresolved; review ambiguity metrics separately rather than relaxing acceptance',flush=True)


if __name__=='__main__':main()
