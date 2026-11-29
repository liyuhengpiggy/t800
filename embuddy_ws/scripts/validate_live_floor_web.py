"""Short real sensor capture verifies live 2D and final export, then restores map."""
import argparse,json,time,urllib.request,uuid
from pathlib import Path


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pause-planned-localization',action='store_true')
    args=parser.parse_args()
    root=Path(__file__).resolve().parents[1];base='http://127.0.0.1:8088'
    def state():return json.load(urllib.request.urlopen(base+'/api/state',timeout=12))
    def action(name,payload=None):
        s=state();data=json.dumps({'action':name,'payload':payload or {}}).encode()
        request=urllib.request.Request(base+'/api/action',data=data,headers={'Origin':base,'X-CSRF-Token':s['csrf'],'Idempotency-Key':uuid.uuid4().hex,'Content-Type':'application/json'})
        return json.load(urllib.request.urlopen(request,timeout=12))['job']
    def wait_job(job,seconds=180):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            result=next((item for item in state()['jobs'] if item['id']==job),{})
            if result.get('state') in ['succeeded','failed']:
                if result['state']=='failed':raise RuntimeError(result['message'])
                return result['result']
            time.sleep(.4)
        raise TimeoutError('Web operation did not finish')
    plan=json.loads((root/'data/operation/route_upgrade_plan.json').read_text());original=plan['selected']
    s=state();runtime=s.get('runtime') or {}
    if runtime.get('active'):
        if args.pause_planned_localization and runtime['kind']=='localization' and runtime.get('map')==original:
            wait_job(action('runtime/stop'))
        else:raise RuntimeError('Do not interrupt an unplanned active task')
    report={'success':False,'motion_commands':False,'scope':'Real short stationary capture and automatic offline export; no walking'}
    try:
        wait_job(action('mapping/start'))
        end=time.monotonic()+50;floor=None
        while time.monotonic()<end:
            s=state();floor=s['scene'].get('floor')
            # Offline export needs >=10 decimated, time-paired frames; a five-frame
            # preview alone only represents about two seconds of capture.
            if floor and floor.get('sampled_frames',0)>=25 and floor.get('cells'):break
            time.sleep(.5)
        report['live_preview']={k:floor.get(k) for k in ['sampled_frames','counts','floor_z','preview_only','navigation_ready']} if floor else None
        saved=wait_job(action('runtime/stop'),240);report['saved']=saved
        assert floor and floor.get('cells') and floor['preview_only'] and not floor['navigation_ready'],report
        assert saved.get('saved') and saved.get('map') and not saved.get('map_warning'),saved
        directory=root/'data/maps'/saved['map'].split('/',1)[1]
        assert (directory/'map.pgm').is_file() and (directory/'map_bundle.json').is_file()
        report['success']=True
    finally:
        s=state()
        if (s.get('runtime') or {}).get('active') and s['runtime']['kind']=='mapping':
            try:wait_job(action('runtime/stop'),240)
            except Exception:pass
        s=state()
        if not (s.get('runtime') or {}).get('active'):
            wait_job(action('map/select',{'id':original}));report['restored_selected_map']=original
            if plan['resume_localization']:wait_job(action('localization/start'));report['localization_restarted']=True
        out=root/'data/live_floor_validation';out.mkdir(parents=True,exist_ok=True)
        (out/'web_live.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2),flush=True)


if __name__=='__main__':main()
