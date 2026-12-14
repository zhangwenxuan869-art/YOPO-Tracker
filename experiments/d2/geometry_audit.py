"""Independent known-point projection/mount and native peer-occlusion audit."""
import argparse,json,re
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

def main():
    p=argparse.ArgumentParser();p.add_argument('--probe',required=True);p.add_argument('--out',required=True);a=p.parse_args()
    root=Path(a.probe);out=Path(a.out);out.mkdir(exist_ok=False,parents=True)
    probe=json.loads((root/'probe.json').read_text());frames=[json.loads(s)for s in (root/'unity_geometry.jsonl').read_text().splitlines()]
    projection=[];pair_centers=[];mounts=[];source_rows=[]
    for row in frames:
        views={}
        for v in row['views']:
            match=re.search(r'Drone_(\d+)/(RGB|Depth)Camera',v['path'])
            if not match:continue
            source=int(match[1]);kind=match[2];views[source,kind]=v
            K=np.array(probe['camera_info'][str(source)]['K']).reshape(3,3)
            q=Rotation.from_quat(v['q']).as_matrix();local=q.T@(np.array(row['target_unity'])-v['p'])
            if local[2]<=0:continue
            expected=[K[0,2]+K[0,0]*local[0]/local[2],K[1,2]-K[1,1]*local[1]/local[2]]
            projection.append(float(np.linalg.norm(np.array(expected)-v['target_uvz'][:2])))
        for source in range(3):
            if (source,'RGB') in views and (source,'Depth') in views:
                x,y=views[source,'RGB'],views[source,'Depth'];pair_centers.append(float(np.linalg.norm(np.array(x['p'])-y['p'])))
    for rec in probe['records']:
        row=min(frames,key=lambda e:abs(e['unix_ns']-rec['capture_ns']))
        view=next(v for v in row['views'] if f'Drone_{rec["source"]}/RGBCamera' in v['path'])
        camera=np.array([view['p'][2],-view['p'][0],view['p'][1]])
        with np.load(root/rec['file'],allow_pickle=False) as data:
            R=Rotation.from_quat(data['quaternion']).as_matrix();mount=R.T@(camera-data['position']);mounts.append(mount)
            source_rows.append({'stage':rec['stage'],'source':rec['source'],'position':data['position'].tolist(),'camera_world':camera.tolist(),'mount_body':mount.tolist(),'image_sha256':rec['image_sha256']})
    bystage={stage:[r for r in source_rows if r['stage']==stage] for stage in {r['stage']for r in source_rows}}
    perturb=[]
    for i in range(3):
        for source in range(3):
            baseline=np.median([r['camera_world']for r in bystage['baseline']if r['source']==source],axis=0)
            changed=np.median([r['camera_world']for r in bystage[f'perturb_{i}']if r['source']==source],axis=0)
            perturb.append({'perturbed_source':i,'observed_source':source,'translation_m':float(np.linalg.norm(changed-baseline))})
    depth={}
    for stage in ['baseline','peer_blocks_target','restore_peer']:
        values=[]
        for rec in probe['records']:
            if rec['source']!=0 or rec['stage']!=stage:continue
            with np.load(root/rec['file'],allow_pickle=False) as data:
                crop=data['depth'][158:173,233:248].astype(float)/1000;valid=crop[(crop>0)&(crop<20)];values.extend(valid.tolist())
        depth[stage]={'pixels':len(values),'median_m':float(np.median(values)) if values else None,'fraction_under3m':sum(x<3 for x in values)/len(values) if values else None}
    mounts=np.array(mounts);result={'status':'PASS','three_native_streams':probe['three_streams'],'independent_projection_max_px':max(projection),'projection_test_basis':'independent pinhole math versus Unity WorldToViewportPoint, not image-keypoint annotation error','rgb_depth_center_max_m':max(pair_centers),'measured_mount_median_body_flu':np.median(mounts,axis=0).tolist(),'measured_mount_max_error_m':float(np.max(np.linalg.norm(mounts-np.array([.16,0,0]),axis=1))),'declared_legacy_mount':[0,0,.1],'network_equivalent_mount':[0,0,0],'perturbations':perturb,'peer_occlusion_depth_roi':depth,'pixel_identity_labelled':False,'truth_to_policy':False,'limits':'static native translations and projected supervision reference; dynamic loop/video evidence recorded separately; no hardware exposure metrology'}
    assert max(projection)<.5 and max(pair_centers)<1e-6
    assert result['measured_mount_max_error_m']<1e-4
    assert all(r['translation_m']<1e-5 for r in perturb if r['perturbed_source']!=r['observed_source'])
    assert all(r['translation_m']>.4 for r in perturb if r['perturbed_source']==r['observed_source'])
    if depth['peer_blocks_target']['fraction_under3m']<=depth['baseline']['fraction_under3m']+.1:result['status']='BLOCKED_PEER_OCCLUSION_NOT_ESTABLISHED'
    (out/'geometry.json').write_text(json.dumps(result,indent=2)+'\n');(out/'source_rows.json').write_text(json.dumps(source_rows,indent=2)+'\n');print(json.dumps(result,indent=2))
if __name__=='__main__':main()
