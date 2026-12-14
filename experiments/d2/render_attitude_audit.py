"""Independent rigid-transform verification under slow analytic native body rotations."""
import argparse,json,re
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from .analyze_live import rows,stats


def main():
    p=argparse.ArgumentParser();p.add_argument('--render',required=True);p.add_argument('--out',required=True);a=p.parse_args()
    root=Path(a.render);out=Path(a.out);out.mkdir(parents=True,exist_ok=False)
    config=json.loads((root/'summary.json').read_text());poses=rows(root/'published_poses.jsonl');observed=rows(root/'unity_geometry.jsonl')
    streams=[[r for r in poses if r['source']==i and r['active']]for i in range(3)];times=[np.array([r['stamp_ns']for r in stream],dtype=np.int64)for stream in streams]
    C=np.array([[0,0,1],[-1,0,0],[0,1,0]]);records=[];projections=[]
    for event in observed:
        t=event['unix_ns']
        if not config['origin_ns']+1_000_000_000<=t<config['origin_ns']+int(config['seconds']*1e9):continue
        for view in event['views']:
            match=re.search(r'Drone_(\d+)/(RGB|Depth)Camera',view['path'])
            if not match:continue
            source=int(match[1]);index=int(np.searchsorted(times[source],t,side='right'))-1
            if index<0:continue
            pose=streams[source][index];age=(t-pose['stamp_ns'])/1e9
            if not 0<=age<=.05:continue
            expected_R=Rotation.from_quat(pose['quaternion']).as_matrix();actual_unity_R=Rotation.from_quat(view['q']).as_matrix();actual_R=C@actual_unity_R@C.T
            expected_p=np.array(pose['position'])+expected_R@np.array([.16,0,0]);actual_p=C@np.array(view['p'])
            angle=float(np.degrees(Rotation.from_matrix(expected_R.T@actual_R).magnitude()));position=float(np.linalg.norm(expected_p-actual_p))
            records.append({'source':source,'kind':match[2],'observer_ns':t,'published_pose_ns':pose['stamp_ns'],'reference_age_ms':age*1000,'camera_position_residual_m':position,'body_equivalent_rotation_residual_deg':angle,'nonzero_reference_rotation_deg':float(np.degrees(Rotation.from_matrix(expected_R).magnitude()))})
            point=actual_unity_R.T@(np.array(event['target_unity'])-view['p'])
            if point[2]>0:
                uv=np.array([240+233.826861*point[0]/point[2],135-233.826861*point[1]/point[2]])
                projections.append(float(np.linalg.norm(uv-view['target_uvz'][:2])))
    assert len(records)>500 and {r['source']for r in records}=={0,1,2}
    assert min(max(r['nonzero_reference_rotation_deg']for r in records if r['source']==i)for i in range(3))>5
    result={'status':'PASS','samples':len(records),'sources':[0,1,2],'rotation_residual_deg':stats([r['body_equivalent_rotation_residual_deg']for r in records]),'camera_position_residual_m':stats([r['camera_position_residual_m']for r in records]),'independent_projection_error_px':stats(projections),'limits':'slow analytic pose fixture with latest-published reference and source-update latency; <=1deg/4cm bounds do not certify exact image exposure alignment; no network or controller running','D3_started':False}
    assert result['rotation_residual_deg']['max']<1. and result['camera_position_residual_m']['max']<.04
    assert result['independent_projection_error_px']['max']<.5
    (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n');(out/'samples.json').write_text(json.dumps(records,separators=(',',':'))+'\n');print(json.dumps(result,indent=2))

if __name__=='__main__':main()
