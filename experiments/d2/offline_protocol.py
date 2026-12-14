"""Sequential D2-only offline checks. Invoke only after live protocol is finished."""
import argparse,json,os,subprocess,sys,time,shutil
from pathlib import Path


def main():
    p=argparse.ArgumentParser();p.add_argument('--runtime',required=True);p.add_argument('--repo',required=True);p.add_argument('--live-protocol',required=True);p.add_argument('--out',required=True);p.add_argument('--preparation-root');p.add_argument('--batch-diagnostic');p.add_argument('--d1-session',default=str(Path(os.environ.get('D1_RUNTIME','/media/wenxuan/SANDISK SSD/YOPO-tracker/D1-runtime'))/'clean_frame_clock_06'));a=p.parse_args()
    runtime=Path(a.runtime);live=Path(a.live_protocol);root=Path(a.out);root.mkdir(parents=True,exist_ok=False)
    protocol=json.loads((live/'protocol.json').read_text())
    if protocol['status']!='RUNTIME_PROTOCOL_FINISHED_REQUIRES_METRIC_ACCEPTANCE':raise RuntimeError('live protocol not finished; no competing GPU workload allowed')
    preparation=Path(a.preparation_root)if a.preparation_root else None
    prior=json.loads((preparation/'offline.json').read_text())if preparation else None
    dataset_root=Path(prior.get('dataset_root',str(preparation/'dataset')))if preparation else root/'dataset'
    manifest={'dataset_root':str(dataset_root),'preparation_root':str(preparation)if preparation else None,'stage':'D2','status':'RUNNING','steps':[],'D3_started':False}
    if a.batch_diagnostic:
        diagnostic=json.loads(Path(a.batch_diagnostic).read_text())
        assert diagnostic['status']=='DIAGNOSED_NOT_ACCEPTED' and diagnostic['strict_failures']
        manifest['batch_numeric_diagnostic']={'path':a.batch_diagnostic,'qualification':'FAIL_ORIGINAL_FP32_TOLERANCE','dependency_policy':'no B3 admission; failed-mode timing may be recorded separately, never promoted to equivalence'}
    def save():
        tmp=root/'offline.tmp';tmp.write_text(json.dumps(manifest,indent=2)+'\n');tmp.replace(root/'offline.json')
    def run(name,arguments,oom_allowed=False):
        if preparation and name in ['native_audit','d1_input_index','geometry_figures','render_only','render_attitude_audit','dataset']:
            entry=next(item for item in prior['steps']if item['name']==name and item['exit_code']==0)
            if name!='dataset':shutil.copytree(preparation/name,root/name)
            manifest['steps'].append({**entry,'reused_from':str(preparation),'reused_without_rerun':True});save();print('REUSE',name,flush=True);return True
        if preparation and name.startswith('fixed_'):
            matches=[item for item in prior['steps']if item['name']==name and item['exit_code']==0]
            if matches and (preparation/name/'summary.json').exists():
                shutil.copytree(preparation/name,root/name)
                shutil.copyfile(preparation/(name+'.log'),root/(name+'.log'))
                manifest['steps'].append({**matches[-1],'reused_from':str(preparation),'reused_without_rerun':True});save();print('REUSE',name,flush=True);return True
        command=[sys.executable,*arguments];print('START',name,flush=True);start=time.time_ns()
        with (root/(name+'.log')).open('xb')as f:result=subprocess.run(command,stdout=f,stderr=subprocess.STDOUT)
        item={'name':name,'command':command,'exit_code':result.returncode,'begin_ns':start,'end_ns':time.time_ns()};manifest['steps'].append(item);save();print('FINISH',name,result.returncode,flush=True)
        if result.returncode:
            text=(root/(name+'.log')).read_text(errors='replace')
            if oom_allowed and ('out of memory' in text.lower() or 'CUDA_ERROR_OUT_OF_MEMORY' in text):item['failure_class']='GPU_OOM';save();return False
            manifest['status']='BLOCKED_TEST';save();raise RuntimeError('D2 check failed: '+name)
        return True
    save()
    run('native_audit',['-m','experiments.d2.native_audit','--runtime',str(runtime),'--repo',a.repo,'--out',str(root/'native_audit')])
    run('d1_input_index',['-m','experiments.d2.d1_input_index','--session',a.d1_session,'--out',str(root/'d1_input_index')])
    run('geometry_figures',['-m','experiments.d2.geometry_figure','--probe',str(runtime/'native_world_probe_02'),'--out',str(root/'geometry_figures')])
    run('render_only',['-m','experiments.d2.render_only','--runtime',str(runtime),'--out',str(root/'render_only'),'--seconds','120'])
    run('render_attitude_audit',['-m','experiments.d2.render_attitude_audit','--render',str(root/'render_only'),'--out',str(root/'render_attitude_audit')])
    stability=live/'S3_stability_30min'
    run('dataset',['-m','experiments.d2.dataset','--runs',str(stability),'--out',str(dataset_root),'--limit','2200'])
    if a.batch_diagnostic:
        diagnostic_cache=json.loads(Path(a.batch_diagnostic).with_name('cache.json').read_text())
        dataset_manifest=json.loads((dataset_root/'manifest.json').read_text())
        assert diagnostic_cache['source_npy_sha256']==dataset_manifest['files']['images.npy']['sha256'],'diagnosis belongs to another dataset'
    from .input_cache import create
    cache_handle=create(dataset_root,root/'input_cache.json')
    try:
        reference=None
        schedule=[['S1','S3','B3','P3'],['S3','B3','P3','S1'],['B3','P3','S1','S3'],['P3','S1','S3','B3'],['S1','B3','S3','P3']]
        manifest['fixed_input_order_schedule']=schedule;manifest['order_design']='first4 rounds balanced positions, fifth predeclared; first S1 supplies same GPU reference';save()
        unavailable=set()
        for repeat,order in enumerate(schedule,1):
            for mode in order:
                if mode in unavailable:continue
                name=f'fixed_{mode}_{repeat:02d}';args=['-m','experiments.d2.benchmark','--mode',mode,'--dataset',str(dataset_root),'--repo',a.repo,'--out',str(root/name),'--warmup','200','--cycles','2000']
                args+=['--image-cache',str(root/'input_cache.json')]
                if reference:args+=['--reference',reference]
                ok=run(name,args,oom_allowed=mode=='P3')
                if not ok:
                    unavailable.add(mode);continue
                result=json.loads((root/name/'summary.json').read_text())
                gates=['allclose_failed_samples','score_mask_flips','raw_choice_flips','frozen_nms_selection_or_acceptance_flips']
                if any(result[key] for key in gates):
                    # Stage D2 explicitly permits failed modes as negative results.
                    # Preserve the original tolerance failure; never declare B3 equivalent.
                    if mode=='B3' and a.batch_diagnostic and all(result[key]==0 for key in gates[1:]):
                        manifest.setdefault('failed_mode_qualifications',[]).append({'run':name,'mode':mode,'status':'FAIL_ORIGINAL_FP32_TOLERANCE','allclose_failed_samples':result['allclose_failed_samples'],'selection_and_masks_equal':True})
                        save()
                    else:
                        manifest['status']='BLOCKED_INTERFACE_EQUIVALENCE';manifest['failed_correctness_check']=name;save();raise RuntimeError('unexplained output or selection difference: '+name)
                if reference is None:reference=str(root/name/'reference')
        if manifest.get('failed_mode_qualifications'):
            manifest['B3_acceptance_dependencies']='DEFERRED: original raw FP32 tolerance failed; no batch admission or continuous batch command-equivalence claim';save()
        else:
            run('batch_identity',['-m','experiments.d2.batch_check','--dataset',str(dataset_root),'--repo',a.repo,'--reference',reference,'--out',str(root/'batch_identity'),'--image-cache',str(root/'input_cache.json')])
        for label,path in [('fault',runtime/'fault_loop_02'),('current',stability)]:
            for source in range(3):
                name=f'replay_{label}_{source}'
                run(name,['-m','experiments.d2.replay','--trace',str(path/f'agent_{source}/callback_trace'),'--repo',a.repo,'--out',str(root/(name+'.json'))])
        for backend in (['single']if manifest.get('failed_mode_qualifications')else ['single','batch']):
            for source in range(3):
                name=f'forward_replay_{backend}_{source}'
                run(name,['-m','experiments.d2.replay','--trace',str(stability/f'agent_{source}/callback_trace'),'--repo',a.repo,'--out',str(root/(name+'.json')),'--forward',backend,'--dataset',str(dataset_root),'--image-cache',str(root/'input_cache.json')])
        run('pytest',['-m','pytest','-q','--junitxml='+str(root/'pytest.xml')])
        for stage in ['D0','D1']:run('artifacts_'+stage,['-m','experiments.artifacts','verify','--stage-dir','delivery/'+stage])
        # Full old 3299-frame numerical regression; no new scene is needed here.
        old=Path('/home/wenxuan/YOPO-tracker/.d0-runtime');reg=root/'legacy_regression';reg.mkdir()
        run('legacy_regression',['-c','from pathlib import Path; from experiments.d1_validate import legacy_regression; legacy_regression(Path('+repr(str(old))+'),Path('+repr(str(reg))+'))'])
        analyses=root/'analyses';analyses.mkdir()
        for item in protocol['runs']:
            if item['exit_code']==0:run('analysis_'+item['name'],['-m','experiments.d2.analyze_live','--run',item['path'],'--out',str(analyses/item['name'])])
        run('visuals',['-m','experiments.d2.visualize','--protocol',str(live),'--analyses',str(analyses),'--out',str(root/'visuals'),'--video-run',str(stability)])
        manifest['status']='CHECKS_FINISHED_REQUIRES_REVIEW_AND_PACKAGING';save();print(manifest['status'],flush=True)

    finally:
        cache_handle.close();cache_handle.unlink()

if __name__=='__main__':main()
