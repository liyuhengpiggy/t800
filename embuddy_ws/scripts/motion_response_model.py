"""Explicit model boundary between desired SI velocity and gait interface input.

No fitted T800 profile is supplied. Synthetic profiles are isolation-only, and
unsupported velocities are rejected rather than promoted to a minimum command.
"""
import json,math
from pathlib import Path
import numpy as np


class MotionResponseModel:
    def __init__(self,profile,identity,*,synthetic_context=False):
        if profile.get('schema')!=1:raise ValueError('Unsupported response schema')
        if profile.get('synthetic_only') is True:
            if not synthetic_context:raise ValueError('Synthetic response cannot enable physical execution')
        elif profile.get('validated') is not True:
            raise ValueError('Physical response model has not passed held-out validation')
        for key in ('product','soc_serial_sha256','gait_sha256','adapter_version','head_chain_sha256'):
            value=identity.get(key)
            if not isinstance(value,str) or not value or profile.get('identity',{}).get(key)!=value:
                raise ValueError('Response identity mismatch: '+key)
        self.profile=profile;self.axes={}
        for axis in ('forward','left','right'):
            data=profile.get('axes',{}).get(axis,{})
            velocities=np.asarray(data.get('actual_velocity',[]),float);inputs=np.asarray(data.get('input',[]),float)
            if (len(velocities)<2 or velocities.shape!=inputs.shape or not np.isfinite(velocities).all() or
                not np.isfinite(inputs).all() or np.any(velocities<=0) or np.any(np.diff(velocities)<=0) or
                np.any(inputs<=0) or np.any(np.diff(inputs)<0) or np.any(inputs>(1. if axis=='forward' else .5))):
                raise ValueError('Invalid response curve: '+axis)
            self.axes[axis]=(velocities,inputs)
        for key in ('onset_delay_upper_sec','stop_delay_upper_sec','deceleration_lower_m_s2','stop_residual_upper_m','model_margin_m'):
            v=profile.get(key)
            if not isinstance(v,(int,float)) or not math.isfinite(v) or v<0:raise ValueError('Invalid model bound: '+key)
        if profile['deceleration_lower_m_s2']<=0:raise ValueError('Positive validated deceleration bound required')
        curvature=profile.get('max_curvature_rad_m',0.)
        if not isinstance(curvature,(int,float)) or not math.isfinite(curvature) or curvature<0:raise ValueError('Invalid curvature support')

    def command(self,vx,vy,wz,*,measured_speed):
        if not all(math.isfinite(v) for v in (vx,vy,wz,measured_speed)):raise ValueError('Invalid velocity')
        if vy!=0 or vx<0:raise ValueError('Reverse or lateral response not supported')
        def axis(name,v):
            if v==0:return 0.
            x,y=self.axes[name]
            if not x[0]<=v<=x[-1]:raise ValueError('Desired velocity outside verified response: '+name)
            return float(np.interp(v,x,y))
        forward=axis('forward',vx);turn=axis('left' if wz>=0 else 'right',abs(wz))*math.copysign(1.,wz)
        if forward and turn:
            if not self.profile.get('combined_turn_validated'):raise ValueError('Combined response unverified')
            if abs(wz)/vx>self.profile.get('max_curvature_rad_m',0):raise ValueError('Combined curvature outside support')
        if abs(measured_speed)>self.axes['forward'][0][-1]:raise ValueError('Measured state outside model support')
        return [forward,0.,turn]

    def ranges(self,speed):
        if not math.isfinite(speed) or speed<0 or speed>self.axes['forward'][0][-1]:raise ValueError('Speed outside stop model support')
        p=self.profile
        # Conservative bound contract; physical parameters require measured coverage.
        stop=speed*p['stop_delay_upper_sec']+speed*speed/(2*p['deceleration_lower_m_s2'])+p['stop_residual_upper_m']+p['model_margin_m']
        return {'zero_command_distance_upper_m':stop,
                'continue_one_lease_then_zero_upper_m':stop+.25*self.axes['forward'][0][-1],
                'scope':'model_support_only; not an obstacle-free assertion'}


def load_model(path,identity,*,synthetic_context=False):
    return MotionResponseModel(json.loads(Path(path).read_text()),identity,synthetic_context=synthetic_context)
