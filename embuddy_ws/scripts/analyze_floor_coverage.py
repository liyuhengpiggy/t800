"""Compare all-height visual projection with classified navigation evidence."""
import argparse,json,time
from pathlib import Path
import numpy as np
from PIL import Image
import yaml
from embuddy_mapping.registration import load_pcd


def main():
    parser=argparse.ArgumentParser();parser.add_argument('map_directory',type=Path);args=parser.parse_args()
    directory=args.map_directory;bundle=json.loads((directory/'map_bundle.json').read_text());config=yaml.safe_load((directory/'map.yaml').read_text())
    points=load_pcd(Path(bundle['source_session'])/'map.pcd');elevation=points@np.array(bundle['floor_normal'])+bundle['floor_offset']
    def cells(mask):return np.unique(np.floor(points[mask,:2]/config['resolution']).astype(np.int64),axis=0)
    all_xy=cells(np.isfinite(points).all(axis=1));height_xy=cells((elevation>=.18)&(elevation<=2.))
    votes=np.load(directory/'evidence.npz');free=votes['free_votes'];occupied=votes['obstacle_votes'];uncertain=votes['uncertain_votes']
    report={'source_map':str(directory),'floor_fit':bundle['floor_fit'],'cells':bundle['cells'],
      'all_height_projection_cells':len(all_xy),'obstacle_height_projection_cells':len(height_xy),
      'ground_seen_once_cells':int((free>0).sum()),'ground_seen_at_least_3_cells':int((free>=3).sum()),
      'ground_cells_rejected_by_low_uncertainty':int(((free>=3)&(uncertain>=3)&(occupied<3)).sum()),
      'note':'All-height projection includes ceilings and elevated objects; it does not prove ground traversability.'}
    out=directory.parents[2]/'data/map_diagnostics'/str(time.time_ns());out.mkdir(parents=True,exist_ok=True)
    (out/'report.json').write_text(json.dumps(report,indent=2))
    import matplotlib;matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    image=np.flipud(np.asarray(Image.open(directory/'map.pgm')))
    origin=np.array(config['origin'][:2]);res=config['resolution'];extent=[origin[0],origin[0]+image.shape[1]*res,origin[1],origin[1]+image.shape[0]*res]
    figure,axes=plt.subplots(1,3,figsize=(15,5),constrained_layout=True)
    axes[0].scatter(points[::8,0],points[::8,1],s=.1,c='#466b82');axes[0].set_title('All heights: looks complete')
    axes[1].scatter(height_xy[:,0]*res,height_xy[:,1]*res,s=.1,c='#24394a');axes[1].set_title('Obstacle height band only')
    axes[2].imshow(image,origin='lower',extent=extent,cmap='gray',vmin=0,vmax=255);axes[2].set_title('Observed ground + obstacle evidence')
    known=np.argwhere(image!=205);low=known.min(axis=0)[::-1]*res+origin-.5;high=known.max(axis=0)[::-1]*res+origin+.5
    for axis in axes:axis.set_aspect('equal');axis.set_xlim(low[0],high[0]);axis.set_ylim(low[1],high[1]);axis.set_xlabel('X (m)');axis.set_ylabel('Y (m)')
    figure.savefig(out/'comparison.png',dpi=150);print(json.dumps(report,indent=2),flush=True);print('diagnostic_dir',out,flush=True)


if __name__=='__main__':main()
