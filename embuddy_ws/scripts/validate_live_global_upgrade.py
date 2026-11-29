"""Restart only the console localization task and observe accepted fresh poses.

No mapping, navigation, initial-pose, mode or velocity action is issued.
"""
import argparse,json,time,urllib.request,uuid
from pathlib import Path


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',required=True)
    parser.add_argument('--observe-existing',action='store_true');a=parser.parse_args()
    base='http://127.0.0.1:8088'
    def state():return json.load(urllib.request.urlopen(base+'/api/state',timeout=6))
    def action(name):
        s=state();request=urllib.request.Request(base+'/api/action',data=json.dumps({'action':name,'payload':{}}).encode(),
              headers={'Origin':base,'X-CSRF-Token':s['csrf'],'Content-Type':'application/json','Idempotency-Key':uuid.uuid4().hex})
        job_id=json.load(urllib.request.urlopen(request,timeout=8))['job'];end=time.monotonic()+120
        while time.monotonic()<end:
            s=state();current=next(j for j in s['jobs'] if j['id']==job_id)
            if current['state'] in ('succeeded','failed'):
                assert current['state']=='succeeded',current
                return
            time.sleep(.4)
        raise TimeoutError(name)
    initial=state();runtime=initial.get('runtime') or {}
    if runtime.get('active'):
        assert runtime['kind']=='localization','Refusing to interrupt a mapping task'
        if not a.observe_existing:action('runtime/stop')
    if not a.observe_existing or not runtime.get('active'):action('localization/start')
    start=time.monotonic();last_report=0;history=[];success=False
    while time.monotonic()-start<150:
        s=state();local=s.get('localization') or {};runtime=s.get('runtime') or {}
        history.append({'elapsed':time.monotonic()-start,'state':local.get('state'),'reason':local.get('reason')})
        if time.monotonic()-last_report>10:
            print(json.dumps(history[-1]),flush=True);last_report=time.monotonic()
        if s.get('localized'):
            assert local['method']=='floor_correlative_or_fpfh_then_icp',local
            assert local['global_metrics']['global_search_method']=='floor_constrained_correlative',local
            assert local['consecutive_matches']>=3
            success=True;break
        if runtime and not runtime.get('active'):break
        time.sleep(.5)
    result={'success':success,'selected':s['selected'],'elapsed_sec':time.monotonic()-start,
            'localization':s.get('localization'),'runtime':s.get('runtime'),'history':history,
            'motion_commands':False,'navigation_ready':s.get('navigation_ready')}
    output=Path(a.output);output.parent.mkdir(parents=True,exist_ok=True);output.write_text(json.dumps(result,indent=2))
    print(json.dumps({k:v for k,v in result.items() if k!='history'}),flush=True)
    assert success,'Live localization did not complete; diagnostics retained'


if __name__=='__main__':main()
