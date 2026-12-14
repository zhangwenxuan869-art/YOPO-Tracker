"""Independent D2 evidence gates: lineage, no truth subscriptions, scoped keys and truthful outcomes."""
import argparse,collections,hashlib,json
from pathlib import Path
import xml.etree.ElementTree as ET


def read(path):return json.loads(Path(path).read_text())
def rows(path):
    with Path(path).open()as f:
        for line in f:
            if line.strip():yield json.loads(line)


def main():
    p=argparse.ArgumentParser();p.add_argument('--protocol',required=True);p.add_argument('--offline',required=True);p.add_argument('--out',required=True);a=p.parse_args()
    protocol_root=Path(a.protocol);offline=Path(a.offline);out=Path(a.out);out.mkdir(parents=True,exist_ok=False)
    protocol=read(protocol_root/'protocol.json');checks=read(offline/'offline.json')
    assert protocol['status']=='RUNTIME_PROTOCOL_FINISHED_REQUIRES_METRIC_ACCEPTANCE'
    assert checks['status']=='CHECKS_FINISHED_REQUIRES_REVIEW_AND_PACKAGING'
    counts=collections.Counter(item['mode']for item in protocol['runs']if 'mode'in item and item['exit_code']==0)
    for mode in protocol['modes']:
        failures=[item for item in protocol['runs']if item.get('mode')==mode and item['exit_code']]
        if failures:assert all(item.get('failure_class')=='GPU_OOM'for item in failures)
        else:assert counts[mode]==5,(mode,counts)
    junit=ET.parse(offline/'pytest.xml').getroot();suites=[junit]if junit.tag=='testsuite'else list(junit.findall('testsuite'))
    tests={key:sum(int(suite.get(key,0))for suite in suites)for key in ['tests','failures','errors','skipped']}
    assert tests['tests']>=77 and tests['failures']==tests['errors']==tests['skipped']==0,tests
    if checks.get('batch_numeric_diagnostic'):
        diagnostic_path=Path(checks['batch_numeric_diagnostic']['path'])
        source_hash=read(diagnostic_path.with_name('cache.json'))['source_npy_sha256']
        assert source_hash==read(Path(checks['dataset_root'])/'manifest.json')['files']['images.npy']['sha256']
    run_checks=[];all_budget=[];all_stable=[];visual_paths=[]
    for item in protocol['runs']:
        if item['exit_code']!=0:continue
        root=Path(item['path']);config=read(root/'run_config.json');result=read(root/'run_result.json');summary=read(offline/'analyses'/item['name']/'summary.json')
        assert result['status']=='COMPLETED' and all(code==0 for code in result['process_exitcodes'].values())
        assert result['D3_started']is False and not result['pva_feedback'] and not result['search_terminal_hold']
        for name,digest in config['source_hashes'].items():
            path=root/'source_snapshot'/name
            assert path.is_file()and hashlib.sha256(path.read_bytes()).hexdigest()==digest,('source snapshot drift',item['name'],name)
        connection_count=(root/'bridge.log').read_text().count('Connection from 127.0.0.1')
        assert connection_count==1,('mixed or reconnected Unity clients',item['name'],connection_count)
        graph=read(root/'ros_graph.json');actors=[r for r in graph if r['node'].startswith('d2_actor_')]
        assert len(actors)==3 and {r['namespace']for r in actors}=={'/drone_0','/drone_1','/drone_2'}
        for actor in actors:
            source=int(actor['node'].rsplit('_',1)[1]);assert actor['namespace']==f'/drone_{source}'
            for topic,_ in actor['subscriptions']:
                assert not topic.startswith(('/character','/coop/','/truth'))
                assert all(f'/drone_{other}/'not in topic for other in range(3)if other!=source),('foreign subscription',actor,topic)
        valid=next(r for r in rows(root/'scenario.jsonl')if r['kind']=='valid_start')
        import numpy as np
        for source in range(3):
            own=valid['own'][str(source)]
            assert np.linalg.norm(np.array(own[1])-valid['initial'][source])<.35 and np.linalg.norm(own[2])<.25
        source_counts=[]
        for source in range(3):
            agent=root/f'agent_{source}';totals=read(agent/'summary.json');assert all(value['balanced']for value in totals['accounting'].values())
            seen=set();adopted=0
            for record in rows(agent/'policies.jsonl'):
                key=tuple(record['key']);assert key[0]==result['world_id']and key[3]==f'drone_{source}'and key not in seen;seen.add(key)
                assert record['service']['key']==record['key']and record['service']['fingerprint']==record['fingerprint']
                assert record['pose_bracket_ns'][0]<=record['capture_ns']<=record['pose_bracket_ns'][1]
                assert record['pose_bracket_ns'][1]-record['pose_bracket_ns'][0]<=40_000_000
                assert record['candidate_ready_ns']<=result['origin_ns']+record['cycle']*100_000_000+90_000_000
                assert record['effective_ns']==result['origin_ns']+(record['cycle']+1)*100_000_000
                adopted+=1
            assert summary['sources'][source]['numeric_echo_mismatches']==0
            source_counts.append({'source':source,'adopted_records':adopted,'duplicate_key_count':0,'input_accounting_balanced':True})
        run_checks.append({'name':item['name'],'mode':result['mode'],'origin_ns':result['origin_ns'],'world_id':result['world_id'],'single_Unity_connection':True,'private_truth_blind_actors':3,'sources':source_counts})
        all_budget.append(summary['all_three_performance_budget_pass']and summary['strict_RTF_budget_pass']);all_stable.append(summary['all_three_tracking_stability']);visual_paths.append(summary['all_three_visual_loops'])
    assert any(visual_paths),'no complete three-source visual control path was demonstrated'
    qualifications={'S1':True,'S3':True,'P3':True,'B3':True};numerical_failures=[]
    for path in sorted(offline.glob('fixed_*/summary.json')):
        result=read(path)
        assert result['stable_cycles']==2000 and result['warmup_cycles']==200
        assert all(result[key]==0 for key in ['score_mask_flips','raw_choice_flips','frozen_nms_selection_or_acceptance_flips'])
        if result['allclose_failed_samples']:
            assert result['mode']=='B3' and checks.get('batch_numeric_diagnostic')
            qualifications['B3']=False;numerical_failures.append({'run':path.parent.name,'failed_samples':result['allclose_failed_samples'],'max_abs':result['all_heads_max_abs']})
    if qualifications['B3']:assert read(offline/'batch_identity/summary.json')['status']=='PASS'
    else:assert checks.get('B3_acceptance_dependencies','').startswith('DEFERRED')
    replays=[]
    for pattern in ['replay_*.json','forward_replay_*.json']:
        for path in sorted(offline.glob(pattern)):
            result=read(path);assert result['status']=='PASS'and not result['per_frame_checkpoint_restoration']
            if result.get('prefix_boundary_contract')=='after_callback_and_candidate_decision':assert not result['pending_candidate_at_prefix_end']
            replays.append({'file':path.name,**result})
    assert len(replays)==(12 if qualifications['B3']else 9),len(replays)
    assert read(offline/'legacy_regression/legacy_all_grid.json')['grids']==49485
    result={'status':'EVIDENCE_AUDITED_WITH_FAILED_QUALIFICATIONS' if numerical_failures else 'CORRECTNESS_EVIDENCE_PASS_PERFORMANCE_SEPARATE','tests':tests,'runtime_runs_checked':len(run_checks),'baseline_interface_checks_pass':True,'all_modes_numeric_qualification_pass':all(qualifications.values()),'mode_numeric_qualification':qualifications,'numeric_failures':numerical_failures,'B3_admission_allowed':qualifications['B3'],'at_least_one_true_three_source_loop':any(visual_paths),'strict_realtime_pass_all_runs':all(all_budget),'tracking_stability_pass_all_runs':all(all_stable),'negative_outcomes_preserved':True,'runs':run_checks,'replays':replays,'D3_started':False}
    (out/'audit.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({k:v for k,v in result.items()if k not in ['runs','replays']},indent=2))

if __name__=='__main__':main()
