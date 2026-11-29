import copy,json
from motion_response_model import MotionResponseModel


def fixture():
    identity={k:'synthetic-fixture' for k in ('product','soc_serial_sha256','gait_sha256','adapter_version','head_chain_sha256')}
    profile={'schema':1,'synthetic_only':True,'identity':identity,'axes':{a:{'actual_velocity':[.2,.5],'input':[.3,.7] if a=='forward' else [.2,.5]} for a in ('forward','left','right')},
        'onset_delay_upper_sec':.2,'stop_delay_upper_sec':.2,'deceleration_lower_m_s2':1.,'stop_residual_upper_m':.05,'model_margin_m':.05,
        'combined_turn_validated':True,'max_curvature_rad_m':2.}
    return profile,identity


def main():
    p,i=fixture()
    try:MotionResponseModel(p,i)
    except ValueError:pass
    else:raise AssertionError('Synthetic model enabled physical execution')
    model=MotionResponseModel(p,i,synthetic_context=True)
    assert model.command(.5,0,.2,measured_speed=.4)==[.7,0.,.2]
    for args in ((.1,0,0),(-.2,0,0),(.3,.1,0),(.3,0,.1),(.1,0,.5)):
        try:model.command(*args,measured_speed=.3)
        except ValueError:pass
        else:raise AssertionError(args)
    for speed in (.0,.2,.5):
        r=model.ranges(speed);assert r['continue_one_lease_then_zero_upper_m']>r['zero_command_distance_upper_m']>=.1
    bad=dict(i,gait_sha256='another')
    try:MotionResponseModel(p,bad,synthetic_context=True)
    except ValueError:pass
    else:raise AssertionError('Wrong gait identity accepted')
    print(json.dumps({'success':True,'motion_commands':False,'checks':['synthetic_model_refused_for_physical','model_identity_bound','desired_to_input_mapping','unsupported_small_inputs_rejected_not_promoted','stop_and_continue_bounds']}))


if __name__=='__main__':main()
