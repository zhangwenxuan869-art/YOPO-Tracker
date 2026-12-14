"""Independent evaluation of scope, actual controller receipts, timing and raw-point quality."""
import argparse,collections,csv,json,hashlib
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from coop.truth import bracket

def rows(path):
    with Path(path).open() as f:return [json.loads(s) for s in f if s.strip()]
def policy_rows(path):
    # Keep every decision, but do not retain large duplicate EKF/model snapshots
    # when only the polynomial-change evidence is used by this evaluator.
    result=[]
    with Path(path).open()as f:
        for line in f:
            if not line.strip():continue
            record=json.loads(line)
            record['new_polynomial_evidence']=record['before']['polynomials']!=record['after']['polynomials']
            for key in ['before','after','targets','costs','planning_reference']:record.pop(key,None)
            result.append(record)
    return result

def stats(values):
    v=np.asarray([x for x in values if x is not None],dtype=float)
    return {'n':len(v),**({k:float(n) for k,n in zip(['min','mean','p50','p95','p99','max'],[v.min(),v.mean(),*np.percentile(v,[50,95,99]),v.max()])} if len(v) else {})}
def csvwrite(path,values):
    if not values:return
    with Path(path).open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(values[0]));w.writeheader();w.writerows(values)
def series(data):
    out={}
    for r in data:
        t=int(r['stamp_ns'])
        if t in out and not np.allclose(out[t]['position'],r['position'],atol=1e-8):raise ValueError('conflicting truth timestamp')
        out[t]=r
    t=np.array(sorted(out),dtype=np.int64)
    return t,np.array([out[int(s)]['position'] for s in t]),np.array([out[int(s)].get('velocity',[0,0,0]) for s in t])
def interp(data,t,barriers,limit):
    choice,reason=bracket(data[0],t,barriers,limit)
    if choice is None:return None,reason
    lo,hi,f=choice
    if np.linalg.norm(data[1][hi]-data[1][lo])>max(1.,20*(int(data[0][hi])-int(data[0][lo]))/1e9):return None,'truth_discontinuity'
    return (data[1][lo]*(1-f)+data[1][hi]*f,data[2][lo]*(1-f)+data[2][hi]*f),None

def main():
    p=argparse.ArgumentParser();p.add_argument('--run',required=True);p.add_argument('--out',required=True);p.add_argument('--warmup-cycles',type=int,default=200);a=p.parse_args()
    run=Path(a.run);out=Path(a.out);out.mkdir(exist_ok=False,parents=True)
    config=json.loads((run/'run_result.json').read_text());origin=config['origin_ns'];duration=config['seconds']
    ev=rows(run/'evaluation.jsonl');scenario=rows(run/'scenario.jsonl')
    target=series([r for r in ev if r['topic']=='/character_0/odom'])
    target_barriers=[r['wall_ns'] for r in scenario if r['kind']=='reset' and r['which']=='global']
    sources=[];measurements=[];perf=[];source_policies=[];own_series=[];own_barriers=[]
    for source in range(3):
        root=run/f'agent_{source}';policies=policy_rows(root/'policies.jsonl');commands=rows(root/'commands.jsonl');events=rows(root/'events.jsonl');cycles=rows(root/'cycles.jsonl')
        source_policies.append(policies)
        local_barriers=[r['wall_ns'] for r in scenario if r['kind']=='reset' and (r['which']=='global' or r['which']==source)]
        own_barriers.append(local_barriers)
        own=series([r for r in ev if r['topic']==f'/drone_{source}/odom']);own_series.append(own)
        ack={r['stamp_ns']:r for r in ev if r['topic']==f'/drone_{source}/position_cmd_accepted'}
        first_by_key={};numeric_bad=hash_equal=accepted_echoes=0;ages=[];clock_invalid=0
        for cmd in commands:
            receipt=ack.get(cmd['command_stamp_ns'])
            if receipt is None:continue
            accepted_echoes+=1;hash_equal+=receipt['raw_sha256']==cmd['raw_sha256']
            fields=['position','velocity','acceleration','yaw','yaw_dot']
            if any(not np.allclose(receipt[k],cmd[k],rtol=0,atol=1e-12) for k in fields):numeric_bad+=1
            key=tuple(cmd['key'])
            if key not in first_by_key:
                end=receipt['dds_source_ns'] if receipt.get('dds_source_ns',0)>0 else receipt['wall_ns'];clock_invalid+=receipt.get('dds_source_ns',0)<=0
                first_by_key[key]=(end,cmd,receipt)
        stable_cycles=[c for c in cycles if a.warmup_cycles<=c['cycle']<int(round(duration*10))]
        expected_stable=max(0,int(round(duration*10))-a.warmup_cycles)
        missing_schedule=sorted(set(range(a.warmup_cycles,int(round(duration*10))))-{c['cycle'] for c in stable_cycles})
        stable_policy=[r for r in policies if a.warmup_cycles<=r['cycle']<int(round(duration*10))]
        for record in policies:
            key=tuple(record['key']);ct=int(record['capture_ns']);truth,reason=interp(target,ct,target_barriers,150_000_000)
            selection=record.get('selection');chosen=selection['selected_point'] if selection else (record.get('target_raw') or [None])[0]
            accepted=record['accepted'];score=selection['selected_score'] if selection else None
            error=None;depth_error=None;bearing=None;oracle_depth=None;oracle_direction=None;distance=None;error_vector=None
            pose=record.get('pose_at_capture')
            if pose is None and record.get('raw_file'):
                with np.load(root/record['raw_file'],allow_pickle=False) as raw:pose={'position':raw['position'].tolist(),'quaternion':raw['quaternion'].tolist()}
            if truth is not None and chosen is not None:
                reference=truth[0]+[0,0,1.2000000476837158];point=np.array(chosen);error_vector=(point-reference).tolist();error=float(np.linalg.norm(point-reference))
                if pose is not None:
                    rot=Rotation.from_quat(pose['quaternion']).as_matrix();v=rot.T@(point-pose['position']);t=rot.T@(reference-pose['position']);distance=float(np.linalg.norm(t))
                    depth_error=float(v[0]-t[0]);bearing=float(np.degrees(np.arccos(np.clip(v@t/(np.linalg.norm(v)*np.linalg.norm(t)),-1,1))))
                    if v[0]>0 and t[0]>0:
                        oracle_depth=float(np.linalg.norm(v/v[0]*t[0]-t));oracle_direction=float(np.linalg.norm(t/t[0]*v[0]-t))
            first=first_by_key.get(key);age=None if first is None else (first[0]-ct)/1e6
            row={'source':source,'cycle':record['cycle'],'key':json.dumps(key),'capture_ns':ct,'adopt_ns':record['adopt_ns'],'accepted':accepted,'selected_score':score,'raw_candidate_exists':any(s>.9 for s in record['scores']),'truth_valid':truth is not None,'truth_missing_reason':reason,'measurement_error_m':error,'error_x_m':None if error_vector is None else error_vector[0],'error_y_m':None if error_vector is None else error_vector[1],'error_z_m':None if error_vector is None else error_vector[2],'target_range_m':distance,'candidate_ready_ns':record.get('candidate_ready_ns',record['adopt_ns']),'filtered_error_m':None if truth is None or record['target_filtered'] is None else float(np.linalg.norm(np.array(record['target_filtered'])-(truth[0]+[0,0,1.2000000476837158]))),'target_speed_mps':None if truth is None else float(np.linalg.norm(truth[1][:2])),'depth_bias_m':depth_error,'ray_angle_error_deg':bearing,'oracle_depth_only_error_m':oracle_depth,'oracle_direction_only_error_m':oracle_direction,'capture_to_freeze_ms':(record['freeze_ns']-ct)/1e6,'capture_to_candidate_ready_ms':(record.get('candidate_ready_ns',record['adopt_ns'])-ct)/1e6,'ready_to_effective_wait_ms':(record['effective_ns']-record.get('candidate_ready_ns',record['adopt_ns']))/1e6,'capture_to_adopt_ms':(record['adopt_ns']-ct)/1e6,'controller_received':first is not None,'capture_to_controller_ms':age,'raw_file':record['raw_file'],'new_polynomial_evidence':record['new_polynomial_evidence']}
            measurements.append(row)
            if a.warmup_cycles<=record['cycle']<int(round(duration*10)) and age is not None:ages.append(age)
            perf.append({'source':source,'cycle':record['cycle'],'capture_ns':ct,'adopt_ns':record['adopt_ns'],'preprocess_ms':record['preprocess_ms'],'h2d_ms':record['service']['h2d_ms'],'forward_ms':record['service']['forward_ms'],'service_wall_ms':record['service']['service_wall_ms'],'queue_ms':record['service']['queue_ms'],'nonservice_residual_including_preprocess_ms':record.get('postprocess_ms'),'capture_to_freeze_ms':(record['freeze_ns']-ct)/1e6,'capture_to_candidate_ready_ms':(record.get('candidate_ready_ns',record['adopt_ns'])-ct)/1e6,'ready_to_effective_wait_ms':(record['effective_ns']-record.get('candidate_ready_ns',record['adopt_ns']))/1e6,'capture_to_controller_ms':age,'new_plan_received':first is not None})
        stable_adopted=sum(tuple(r['key']) in first_by_key for r in stable_policy)
        stable_new=sum(tuple(r['key']) in first_by_key and r['new_polynomial_evidence'] for r in stable_policy)
        span=max(0,duration-a.warmup_cycles/10)
        rejects=collections.Counter(e.get('reason',e['kind']) for e in events if e['kind'] not in ['paired','sync_decision'])
        active_mask=(own[0]>=origin)&(own[0]<origin+int(duration*1e9))
        active_t=own[0][active_mask];active_p=own[1][active_mask]
        motion=float(np.max(np.linalg.norm(active_p-active_p[0],axis=1))) if len(active_p) else 0
        first_ground=next((int(t) for t,p in zip(active_t,active_p) if p[2]<.3),None)
        foreign=[e for e in events if e['kind']=='foreign_response_rejected']
        source_rows=[r for r in measurements if r['source']==source]
        accepted_rows=[r for r in source_rows if r['accepted'] and r['truth_valid']]
        source_result={'source':source,'nominal_cycles':len(cycles),'stable_cycles':expected_stable,'recorded_stable_cycles':len(stable_cycles),'missing_scheduled_cycle_ids':missing_schedule,'requests':sum(r['request'] for r in stable_cycles),'stable_adoptions':len(stable_policy),'stable_new_plans_received':stable_new,'received_adoptions_including_old_reference':stable_adopted,'received_adoption_hz_upper_bound':stable_adopted/span if span else None,'new_plan_count_rule':'conservative: full polynomial coefficients change and actual native command receipt; adopted state retaining an old reference does not count; numeric-identical recomputation cannot be identified by these legacy logs','stable_seconds':span,'valid_new_plan_hz':stable_new/span if span else None,'new_plan_missing_fraction':1-stable_new/expected_stable if expected_stable else None,'end_to_end_ms':stats(ages),'over_100ms_fraction':sum(x>100 for x in ages)/len(ages) if ages else None,'capture_to_candidate_ready_ms':stats([r['capture_to_candidate_ready_ms'] for r in source_rows if a.warmup_cycles<=r['cycle']<int(round(duration*10))]),'candidate_ready_to_effective_wait_ms':stats([r['ready_to_effective_wait_ms'] for r in source_rows if a.warmup_cycles<=r['cycle']<int(round(duration*10))]),'all_published_commands':len(commands),'controller_accepted_echoes':accepted_echoes,'numeric_echo_mismatches':numeric_bad,'binary_echo_matches':hash_equal,'first_plan_dds_clock_missing':clock_invalid,'motion_extent_m':motion,'first_below03m_ns':first_ground,'first_below03m_elapsed_s':None if first_ground is None else (first_ground-origin)/1e9,'minimum_altitude_m':float(active_p[:,2].min()) if len(active_p) else None,'visual_control_loop_proven':accepted_echoes>30 and motion>.5,'tracking_stability_failed':first_ground is not None,'policy_frames':len(policies),'accepted_observations':len(accepted_rows),'truth_covered':sum(r['truth_valid'] for r in source_rows),'truth_denominator':len(source_rows),'accepted_observation_error_m':stats([r['measurement_error_m'] for r in accepted_rows]),'high_score_wrong_over1m':sum(r['selected_score'] is not None and r['selected_score']>=.99 and r['measurement_error_m']>1 for r in accepted_rows),'rejects':dict(rejects),'foreign_rejections':len(foreign),'foreign_rejections_preserve_slots':all(e['busy_before']==e['busy_after'] for e in foreign),'cycle_reasons':dict(collections.Counter(c['reason'] for c in stable_cycles if c['reason']))}
        source_result['performance_budget_pass']=bool(ages and source_result['end_to_end_ms']['p95']<=100 and source_result['over_100ms_fraction']<=.01 and source_result['valid_new_plan_hz']>=9.9)
        healthy=[r for r in accepted_rows if first_ground is None or r['capture_ns']<first_ground]
        source_result['accepted_error_before_first_ground_m']=stats([r['measurement_error_m'] for r in healthy])
        source_result['post_ground_measurements']=sum(first_ground is not None and r['capture_ns']>=first_ground for r in source_rows)
        source_result['range_error_bins']=[]
        for low,high in [(0,3),(3,5),(5,8),(8,12),(12,20),(20,1e9)]:
            subset=[r for r in healthy if r['target_range_m'] is not None and low<=r['target_range_m']<high]
            source_result['range_error_bins'].append({'range_low_m':low,'range_high_m':None if high==1e9 else high,'accepted_frames':len(subset),'error_m':stats([r['measurement_error_m'] for r in subset]),'within05':sum(r['measurement_error_m']<=.5 for r in subset),'depth_bias_m':stats([r['depth_bias_m'] for r in subset])})
        sources.append(source_result)
    grid=[];indices=[0]*3;last=[None]*3;closest=[]
    # Observation ready time and future controller activation are separate clocks.
    # Only later-adopted candidates are retained here: retrospective diagnostic,
    # never reported as complete online visibility or identity coverage.
    source_policies=[sorted(v,key=lambda r:r.get('candidate_ready_ns',r['adopt_ns'])) for v in source_policies]
    for t in range(origin,origin+int(duration*1e9),50_000_000):
        gt,reason=interp(target,t,target_barriers,150_000_000)
        accepted=[];good=[];highwrong=[];errors=[]
        for i,policies in enumerate(source_policies):
            while indices[i]<len(policies) and policies[indices[i]].get('candidate_ready_ns',policies[indices[i]]['adopt_ns'])<=t:last[i]=policies[indices[i]];indices[i]+=1
            r=last[i];ok=r is not None and r['accepted'] and 0<=t-r['capture_ns']<=75_000_000
            if r is not None and any(r['capture_ns']<b<=t for b in own_barriers[i]):ok=False
            sel=None if r is None else r.get('selection');point=None if r is None else (sel['selected_point'] if sel else (r.get('target_raw') or [None])[0])
            e=None if gt is None or point is None or not ok else float(np.linalg.norm(np.array(point)-(gt[0]+[0,0,1.2000000476837158])))
            accepted.append(ok);good.append(e is not None and e<=.5);highwrong.append(e is not None and e>1 and sel is not None and sel['selected_score']>=.99);errors.append(e)
        pair_dist=[]
        body=[interp(own_series[i],t,own_barriers[i],40_000_000)[0] for i in range(3)]
        if all(x is not None for x in body):
            pair_dist=[float(np.linalg.norm(body[i][0]-body[j][0])) for i,j in [(0,1),(0,2),(1,2)]];closest.extend(pair_dist)
        grid.append({'time_ns':t,'target_truth_valid':gt is not None,'fresh_accepted_count':sum(accepted),'fresh_correct_count':sum(good),'all_fresh_observations_missing':not any(accepted),'none_fresh_correct':not any(good),'any_high_score_wrong':any(highwrong),'high_wrong_with_correct_other':any(highwrong[i] and any(good[j] for j in range(3) if j!=i) for i in range(3)),'source0_error_m':errors[0],'source1_error_m':errors[1],'source2_error_m':errors[2],'closest_pair_m':min(pair_dist) if pair_dist else None})
    valid=[g for g in grid if g['target_truth_valid']];high=[g for g in valid if g['any_high_score_wrong']]
    summary={'status':'ANALYZED','run':str(run),'mode':config['mode'],'runtime_capture_completed':config['status']=='COMPLETED','experiment_success_not_implied':True,'sources':sources,'all_three_visual_loops':all(s['visual_control_loop_proven'] for s in sources),'all_three_performance_budget_pass':all(s['performance_budget_pass'] for s in sources),'native_step_RTF':config['native_step_RTF'],'all_three_tracking_stability':not any(s['tracking_stability_failed'] for s in sources),'strict_RTF_budget_pass':all(v is not None and v>=1 for v in config['native_step_RTF'].values()),'common_20hz_grid':{'total':len(grid),'truth_valid':len(valid),'all_fresh_observations_missing':sum(g['all_fresh_observations_missing'] for g in valid),'none_fresh_correct':sum(g['none_fresh_correct'] for g in valid),'high_score_wrong':len(high),'high_wrong_with_correct_other':sum(g['high_wrong_with_correct_other'] for g in high),'geometric_nearest_distance_m':stats(closest)},'metric_scope':'retrospective independent-agent diagnostics on later-adopted candidates, available at candidate_ready_ns; 20Hz latest past point, no fusion; activation is a separate future event; identity not pixel-labelled; not complete online observation or paper tracking coverage','D3_started':False}
    csvwrite(out/'measurements.csv',measurements);csvwrite(out/'pipeline.csv',perf);csvwrite(out/'team_diagnostic_grid.csv',grid)
    (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
