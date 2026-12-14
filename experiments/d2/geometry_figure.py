"""Native sensor evidence: three distinct views, isolated perturbation, peer depth occlusion."""
import argparse,json
from pathlib import Path
import numpy as np


def main():
    p=argparse.ArgumentParser();p.add_argument('--probe',required=True);p.add_argument('--out',required=True);a=p.parse_args()
    root=Path(a.probe);out=Path(a.out);out.mkdir(parents=True,exist_ok=False)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    probe=json.loads((root/'probe.json').read_text());geometry=[json.loads(v)for v in (root/'unity_geometry.jsonl').read_text().splitlines()]
    stages=['baseline','perturb_0','perturb_1','perturb_2','peer_blocks_target','restore_peer'];fig,axes=plt.subplots(len(stages),3,figsize=(12,14),constrained_layout=True)
    index=[]
    for row,stage in enumerate(stages):
        for source in range(3):
            files=sorted(root.glob(f'{stage}_{source}_*.npz'));path=files[len(files)//2]
            with np.load(path,allow_pickle=False)as data:
                record=next(r for r in probe['records']if r['file']==path.name);observer=min(geometry,key=lambda r:abs(r['unix_ns']-record['capture_ns']));view=next(v for v in observer['views']if f'Drone_{source}/RGBCamera'in v['path']);uv=view['target_uvz'][:2]
                axes[row,source].imshow(data['rgb']);axes[row,source].scatter([uv[0]],[uv[1]],marker='+',s=60,c='yellow',linewidths=1);axes[row,source].set_axis_off();axes[row,source].set_title(f'{stage} / drone_{source}',fontsize=9)
                index.append({'stage':stage,'source':source,'file':path.name,'position':data['position'].tolist(),'quaternion':data['quaternion'].tolist(),'projected_reference_uv':uv,'observer_gap_ms':abs(observer['unix_ns']-record['capture_ns'])/1e6})
    fig.suptitle('Same native world: distinct native RGB views; yellow cross = projected world reference');fig.savefig(out/'native_three_views.png',dpi=150);plt.close(fig)
    fig,axes=plt.subplots(1,3,figsize=(12,3),constrained_layout=True)
    for ax,stage in zip(axes,['baseline','peer_blocks_target','restore_peer']):
        path=sorted(root.glob(f'{stage}_0_*.npz'))[2]
        with np.load(path,allow_pickle=False)as data:im=ax.imshow(data['depth'].astype(float)/1000,vmin=0,vmax=8,cmap='viridis')
        import matplotlib.patches as patches
        ax.add_patch(patches.Rectangle((233,158),15,15,fill=False,edgecolor='red'));ax.set_title(stage);ax.set_axis_off()
    fig.colorbar(im,ax=axes.tolist(),label='Native axial depth (m)',shrink=.8);fig.savefig(out/'peer_occlusion_depth.png',dpi=160);plt.close(fig)
    (out/'figure_index.json').write_text(json.dumps({'status':'GENERATED','frames':index,'sampling':'middle of each predeclared 5-frame static stage, no selection by detection outcome','limits':'physical geometric evidence; projection overlay is not a manually labelled person keypoint/mask or detector output; no cooperative localization claim'},indent=2)+'\n')

if __name__=='__main__':main()
