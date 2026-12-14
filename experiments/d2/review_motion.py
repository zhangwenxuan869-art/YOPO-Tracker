"""Independent D1 raw callback/estimator reconstruction and error-source diagnostics."""
import argparse,csv,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from experiments.d0_reaudit.trace import read_blob,read_array,decode as state_decode
from experiments.d0_reaudit.cdr import image,odometry
from experiments.d0_reaudit.math import decode
from experiments.d0_reaudit.ekf import LegacyEKF
from coop.truth import bracket

def main():
    p=argparse.ArgumentParser();p.add_argument('--session',required=True);p.add_argument('--out',required=True);a=p.parse_args();root=Path(a.session);out=Path(a.out);out.mkdir(parents=True,exist_ok=False)
    primary=root/'policy';evaluation=root/'evaluation';events=[json.loads(s)for s in (primary/'events.jsonl').read_text().splitlines()];ev=[json.loads(s)for s in (evaluation/'events.jsonl').read_text().splitlines()]
    resets=sorted(e.get('dds_source_ns',e['wall_ns'])for e in ev if e.get('topic')=='/respawn')
    truths=[odometry(read_blob(evaluation,e['blob'])) for e in ev if e.get('topic')=='/character_0/odom'];truths=sorted(truths,key=lambda x:x['stamp_ns']);T=np.array([e['stamp_ns'] for e in truths],dtype=np.int64)
    ekf=LegacyEKF();pose=None;frame=None;decoded=None;rows=[];epoch=0;max_filter_error=0.;current=None
    for event in events:
        if event['kind']=='callback_begin':
            method=event['method']
            if method=='callback_odometry':pose=odometry(read_blob(primary,event['arguments'][0]['blob']))
            elif method=='callback_respawn':ekf=LegacyEKF();epoch+=1
            elif method=='callback_images':
                frame=image(read_blob(primary,event['arguments'][1]['blob']));current={'before':event['state'],'pose':pose}
        elif event['kind']=='policy':
            outputs={k:read_array(primary,v) for k,v in event['outputs'].items()};decoded=decode(outputs,pose)
            action,accepted=ekf.step(decoded['target_world'],decoded['cost'],decoded['score'])
            current.update(action=action,accepted=bool(accepted),point=decoded['target_world'][:,action],selected_score=float(decoded['score'][action]))
        elif event['kind']=='callback_end' and event['method']=='callback_images':
            after=state_decode(event['state']['ekf'])
            for k in ['x','Sigma','anchor','blind_time']:
                error=float(np.max(abs(np.asarray(getattr(ekf,k))-np.asarray(after[k]))));max_filter_error=max(max_filter_error,error)
            assert ekf.lost==after['lost'] and np.array_equal(ekf.hits,after['hits'])
            capture=frame['stamp_ns'];interval,reason=bracket(T,capture,resets,150_000_000)
            row={'frame':len(rows),'epoch':epoch,'capture_ns':capture,'accepted':current['accepted'],'selected_id':current['action'],'selected_score':current['selected_score'],'truth_valid':interval is not None,'truth_reason':reason,'target_speed_mps':None,'error_3d_m':None,'filtered_error_m':None,'depth_bias_m':None,'bearing_xy_deg':None,'oracle_depth_error_m':None,'oracle_direction_error_m':None,'best_threshold_grid_error_m':None}
            if interval is not None:
                lo,hi,f=interval;p0,p1=truths[lo],truths[hi]
                truth=p0['position']*(1-f)+p1['position']*f+[0,0,1.2000000476837158];velocity=p0['velocity']*(1-f)+p1['velocity']*f
                row['target_speed_mps']=float(np.linalg.norm(velocity[:2]));row['error_3d_m']=float(np.linalg.norm(current['point']-truth));row['filtered_error_m']=None if ekf.lost else float(np.linalg.norm(ekf.x[:3]-truth))
                R=Rotation.from_quat(current['pose']['quaternion_xyzw']).as_matrix();v=R.T@(current['point']-current['pose']['position']);t=R.T@(truth-current['pose']['position'])
                row['depth_bias_m']=float(v[0]-t[0]);row['bearing_xy_deg']=float(abs(np.degrees((np.arctan2(v[1],v[0])-np.arctan2(t[1],t[0])+np.pi)%(2*np.pi)-np.pi)))
                if v[0]>0 and t[0]>0:
                    row['oracle_depth_error_m']=float(np.linalg.norm(v/v[0]*t[0]-t));row['oracle_direction_error_m']=float(np.linalg.norm(t/t[0]*v[0]-t))
                mask=decoded['score']>.9
                row['best_threshold_grid_error_m']=float(np.linalg.norm(decoded['target_world'][:,mask]-truth[:,None],axis=0).min()) if mask.any() else None
            rows.append(row)
    def summary(group):
        accepted=[r for r in group if r['accepted'] and r['truth_valid']]
        return {'frames':len(group),'truth_valid':sum(r['truth_valid'] for r in group),'accepted':len(accepted),'within05':sum(r['error_3d_m']<=.5 for r in accepted),'error_median_p95':np.percentile([r['error_3d_m'] for r in accepted],[50,95]).tolist() if accepted else None,'oracle_depth_within05':sum(r['oracle_depth_error_m'] is not None and r['oracle_depth_error_m']<=.5 for r in accepted),'oracle_direction_within05':sum(r['oracle_direction_error_m'] is not None and r['oracle_direction_error_m']<=.5 for r in accepted)}
    motion=[r for r in rows if r['truth_valid'] and r['target_speed_mps']>.5];bad=[r for r in rows if 232<=r['frame']<=246]
    result={'status':'PASS','basis':'original CDR and five outputs, independent E0 estimator chain; reviewer CSV not used','full_frames':len(rows),'filter_state_max_abs':max_filter_error,'same_epoch_truth':summary(rows),'motion':summary(motion),'high_score_depth_segment_232_246':summary(bad),'segment_min_selected_score':min(r['selected_score']for r in bad),'segment_depth_bias_median':float(np.median([r['depth_bias_m']for r in bad])),'segment_bearing_xy_median_deg':float(np.median([r['bearing_xy_deg']for r in bad])),'limits':'oracle replacements evaluator only; no fusion, no localization gain claim, no IID statistics'}
    assert len(rows)==300 and max_filter_error<1e-9
    with (out/'frames.csv').open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
if __name__=='__main__':main()
