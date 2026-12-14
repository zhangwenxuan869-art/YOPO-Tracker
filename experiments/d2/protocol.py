"""Run stage-D2 predeclared repeats sequentially; preserve failures and stop on infrastructure errors."""
import argparse,json,os,subprocess,sys,time
from pathlib import Path

def main():
    p=argparse.ArgumentParser();p.add_argument('--runtime',required=True);p.add_argument('--repo',required=True);p.add_argument('--out',required=True);p.add_argument('--modes',nargs='+',default=['S3','S1','B3','P3']);p.add_argument('--repeat',type=int,default=5);p.add_argument('--seconds',type=float,default=220);p.add_argument('--stability',action='store_true');a=p.parse_args()
    root=Path(a.out);root.mkdir(exist_ok=False,parents=True);manifest={'status':'RUNNING','modes':a.modes,'repeats_requested':a.repeat,'seconds_per_repeat':a.seconds,'warmup_cycles':200,'stable_cycles_target':2000,'conditions':{'native_original_controller':True,'network_weights_changed':False,'search_hold':False,'pva_feedback':False,'pixel_recording_performance':False},'runs':[],'D3_started':False}
    def save():
        temp=root/'protocol.tmp';temp.write_text(json.dumps(manifest,indent=2)+'\n');temp.replace(root/'protocol.json')
    save()
    for mode in a.modes:
        for repeat in range(a.repeat):
            name=f'{mode}_repeat_{repeat+1:02d}';out=root/name;log=root/(name+'.log')
            command=[sys.executable,'-m','experiments.d2.live','--runtime',a.runtime,'--repo',a.repo,'--out',str(out),'--mode',mode,'--seconds',str(a.seconds),'--full-samples','0','--viewer-off','--trace-seconds','0']
            print('START',name,flush=True);begin=time.time_ns()
            with log.open('xb') as f:result=subprocess.run(command,stdout=f,stderr=subprocess.STDOUT)
            item={'name':name,'mode':mode,'repeat':repeat+1,'begin_ns':begin,'end_ns':time.time_ns(),'exit_code':result.returncode,'path':str(out)}
            manifest['runs'].append(item);save();print('FINISH',name,'exit',result.returncode,flush=True)
            if result.returncode:
                text=log.read_text(errors='replace')+'\n'+'\n'.join(p.read_text(errors='replace') for p in out.glob('*error*'))
                if 'out of memory' in text.lower() or 'CUDA_ERROR_OUT_OF_MEMORY' in text:
                    item['failure_class']='GPU_OOM';item['remaining_repeats']='not repeated at unchanged infeasible allocation';save();break
                manifest['status']='STOPPED_INFRASTRUCTURE_ERROR';save();return 1
    if a.stability:
        name='S3_stability_30min';out=root/name;command=[sys.executable,'-m','experiments.d2.live','--runtime',a.runtime,'--repo',a.repo,'--out',str(out),'--mode','S3','--seconds','1800','--full-samples','20000','--viewer-off','--trace-seconds','30']
        print('START',name,flush=True)
        with (root/(name+'.log')).open('xb') as f:result=subprocess.run(command,stdout=f,stderr=subprocess.STDOUT)
        manifest['runs'].append({'name':name,'path':str(out),'exit_code':result.returncode});save()
        if result.returncode:manifest['status']='STOPPED_STABILITY_INFRASTRUCTURE_ERROR';save();return 1
    manifest['status']='RUNTIME_PROTOCOL_FINISHED_REQUIRES_METRIC_ACCEPTANCE';save();print(manifest['status'],flush=True);return 0
if __name__=='__main__':raise SystemExit(main())
