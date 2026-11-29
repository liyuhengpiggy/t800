"""Response-veto tests plus replay of a human-labelled passive comparison."""
import argparse,json,math
from pathlib import Path
import numpy as np
from leg_motion_evidence import LegMotionEvidence
from predictive_turn import PredictiveTurn


def main():
    p=argparse.ArgumentParser();p.add_argument('--capture',type=Path);a=p.parse_args()
    observer=LegMotionEvidence();flags=[]
    for i in range(100):
        q=np.zeros(43);q[2]=.1*math.sin(i*.4);q[8]=-.1*math.sin(i*.4)
        flags.append(observer.update(i*.1,q,.06*math.sin(i*.4))['response_observed'])
    assert False in flags and True not in flags
    for i in range(100,125):
        q=np.zeros(43);q[3]=.3*math.sin((i-100)*.4)
        state=observer.update(i*.1,q,-.03*(i-100))
    assert state['response_observed'] is True and not state['foot_contact_verified']
    turn=PredictiveTurn(revalidate_progress=True);commands=[]
    for i in range(100):
        command=turn.update(i*.1,-.24+.02*math.sin(i*.4),.2*math.cos(i*.4),.2,response_observed=False)
        commands.append(command);assert not turn.response_seen and turn.diagnostics['predicted_coast_rad']==0.
    assert all(abs(u+.3)<1e-8 for u in commands[-20:])
    for i in range(100,110):command=turn.update(i*.1,-.18,.15,.2,response_observed=False)
    assert command==0.,'Posture motion must not rearm a turn already inside acceptance band'
    turn.update(11.,-.5,-.2,.2,response_observed=True)
    assert abs(turn.diagnostics['pending_input_turn_rad'])<1e-8,'Unconfirmed input history leaked into motion prediction'
    recorded=None
    if a.capture:
        from analyze_gait_observation import analyze
        rows=[json.loads(line) for line in (a.capture/'samples.jsonl').read_text().splitlines()]
        report=analyze(rows);assert len(report['episodes'])==2
        observer=LegMotionEvidence();states=[]
        for row in rows:
            state=observer.update(row['at'],row['joint']['position'],row['reference']['reference_base']['yaw_rad'])
            states.append((row['at'],state))
        recorded=[]
        for episode in report['episodes']:
            selected=[s for t,s in states if episode['start_at']<=t<=episode['end_at']+.4]
            recorded.append({'episode':episode['episode'],'leg_or_net_orientation_evidence':sum(s['response_observed'] is True for s in selected),
                'posture_only_evidence':sum(s['response_observed'] is False for s in selected),'samples':len(selected)})
        assert recorded[0]['leg_or_net_orientation_evidence']==0 and recorded[0]['posture_only_evidence']>0,recorded
        assert recorded[1]['leg_or_net_orientation_evidence']>0,recorded
    print(json.dumps({'success':True,'motion_commands':False,'checks':['waist_sway_not_gait','large_leg_articulation_supported','no_imagined_coast_from_posture','no_micro_rearm_in_accepted_band','unconfirmed_history_cleared'],
        'passive_replay':recorded,'limits':'Not a contact detector or commissioned gait classifier'}))


if __name__=='__main__':main()
