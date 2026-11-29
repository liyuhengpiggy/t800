"""Preview observations stay conservative across duplicate frames and resets."""
import json
from pathlib import Path
import numpy as np
from live_floor_preview import LiveFloorPreview


def main():
    rng=np.random.default_rng(11)
    floor=np.column_stack([rng.uniform(-3,3,(18000,2)),rng.normal(-.5,.002,18000)])
    wall=np.column_stack([np.full(5000,2.),rng.uniform(-3,3,5000),rng.uniform(-.3,1.4,5000)])
    points=np.vstack([floor,wall]);sensor=np.array([0.,0.,1.])
    preview=LiveFloorPreview();first=preview.update(points,sensor,1);assert not first['cells']
    assert preview.update(points,sensor,1)['sampled_frames']==1
    preview.update(points,sensor,2);result=preview.update(points,sensor,3)
    assert result['counts']['free']>500 and result['counts']['occupied']>20,result['counts']
    assert abs(result['floor_z']+.5)<.02 and not result['navigation_ready']
    low=np.repeat([[1.05,1.05,-.38]],10,axis=0)
    for stamp in [4,5,6]:result=preview.update(np.vstack([points,low]),sensor,stamp)
    assert [10,10,-1] in result['cells'],'Low ambiguous object must not become free'
    reset=preview.update(points,sensor,0);assert reset['sampled_frames']==1 and not reset['cells']
    empty=LiveFloorPreview().update(wall,sensor,1);assert not empty['cells']
    report={'success':True,'checks':['floor_fit','repeat_observations','duplicate_frame_not_counted','obstacle_overrides_free',
      'uncertain_low_object_not_free','device_clock_reset_clears_preview','walls_only_not_free'],
      'scope':'Synthetic incremental preview; not a certified traversability map'}
    out=Path(__file__).resolve().parents[1]/'data/live_floor_validation';out.mkdir(parents=True,exist_ok=True)
    (out/'validation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)


if __name__=='__main__':main()
