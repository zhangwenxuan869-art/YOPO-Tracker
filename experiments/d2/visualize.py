"""Plot measured resources/timing and export timestamped native sensor video, preserving gaps."""
import argparse,bisect,csv,json,subprocess
from pathlib import Path
import numpy as np
from .analyze_live import rows,policy_rows


def main():
    p=argparse.ArgumentParser();p.add_argument('--protocol',required=True);p.add_argument('--analyses',required=True);p.add_argument('--out',required=True);p.add_argument('--video-run');a=p.parse_args()
    out=Path(a.out);out.mkdir(parents=True,exist_ok=False)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    protocol=json.loads((Path(a.protocol)/'protocol.json').read_text());aggregate=[]
    fig,axes=plt.subplots(2,2,figsize=(12,8),constrained_layout=True)
    colors={'S1':'#4477aa','S3':'#ee6677','P3':'#228833','B3':'#aa3377'}
    for item in protocol['runs']:
        run=Path(item['path']);analysis=Path(a.analyses)/item['name']/'summary.json'
        if not analysis.exists():continue
        summary=json.loads(analysis.read_text());resources=rows(run/'resources.jsonl');mode=summary['mode']
        elapsed=np.array([r['elapsed_s']for r in resources]);pss=[sum(v.get('pss') or 0 for v in r['processes'].values())/2**30 for r in resources]
        gpu=[];util=[]
        for r in resources:
            try:fields=[float(v.strip())for v in r['gpu_csv'].split(',')[:2]];util.append(fields[0]);gpu.append(fields[1])
            except ValueError:util.append(np.nan);gpu.append(np.nan)
        axes[0,0].plot(elapsed,pss,color=colors[mode],alpha=.5,label=mode)
        axes[0,1].plot(elapsed,gpu,color=colors[mode],alpha=.5,label=mode)
        for s in summary['sources']:
            aggregate.append({'run':item['name'],'mode':mode,'source':s['source'],'stable_cycles':s['stable_cycles'],'new_plan_hz':s['valid_new_plan_hz'],'capture_to_controller_p95_ms':s['end_to_end_ms'].get('p95'),'first_ground_s':s['first_below03m_elapsed_s'],'budget_pass':s['performance_budget_pass'],'RTF':summary['native_step_RTF'].get(f'/drone_{s["source"]}/integration_steps'),'PSS_peak_GiB':max(pss) if pss else None,'GPU_system_peak_MiB':float(np.nanmax(gpu)) if gpu else None})
            if s['end_to_end_ms'].get('p95') is not None:axes[1,0].scatter(mode,s['end_to_end_ms']['p95'],color=colors[mode],alpha=.55)
            axes[1,1].scatter(mode,s['valid_new_plan_hz'],color=colors[mode],alpha=.55)
    axes[0,0].set(xlabel='Wall time (s)',ylabel='Sum process PSS (GiB)');axes[0,1].set(xlabel='Wall time (s)',ylabel='System GPU memory (MiB)')
    axes[1,0].axhline(100,color='black',linestyle='--');axes[1,0].set(ylabel='Capture to native receipt P95 (ms)')
    axes[1,1].axhline(9.9,color='black',linestyle='--');axes[1,1].set(ylabel='Unique new plans received (Hz)')
    for ax in axes.flat:ax.grid(alpha=.2)
    handles,labels=axes[0,0].get_legend_handles_labels();unique=dict(zip(labels,handles));axes[0,0].legend(unique.values(),unique.keys())
    fig.suptitle('D2 native independent loops: all repeated runs, failures retained');fig.savefig(out/'resources_and_latency.png',dpi=180);plt.close(fig)
    with (out/'run_source_metrics.csv').open('w',newline='')as f:w=csv.DictWriter(f,fieldnames=list(aggregate[0]));w.writeheader();w.writerows(aggregate)
    video_manifest=[]
    if a.video_run:
        import cv2
        run=Path(a.video_run);config=json.loads((run/'run_result.json').read_text());origin=config['origin_ns']
        policies=[policy_rows(run/f'agent_{i}/policies.jsonl')for i in range(3)];times=[[r['capture_ns']for r in v]for v in policies]
        analysis=json.loads((Path(a.analyses)/run.name/'summary.json').read_text());ground=[s['first_below03m_elapsed_s']for s in analysis['sources']if s['first_below03m_elapsed_s'] is not None]
        windows=[('valid_start',0.,8.)]
        if ground:windows.append(('first_ground_failure',max(0,min(ground)-4),min(config['seconds'],min(ground)+4)))
        for name,begin,end in windows:
            filename=name+'.mp4';temporary=out/(name+'.temporary.mp4');writer=cv2.VideoWriter(str(temporary),cv2.VideoWriter_fourcc(*'mp4v'),10,(1440,318));assert writer.isOpened()
            frames=[]
            try:
                for frame_index,t in enumerate(np.arange(begin,end,.1)):
                    stamp=origin+int(t*1e9);canvas=np.zeros((318,1440,3),dtype='u1');refs=[]
                    for source in range(3):
                        index=bisect.bisect_right(times[source],stamp)-1
                        r=policies[source][index] if index>=0 else None
                        available=r is not None and 0<=stamp-r['capture_ns']<=150_000_000 and r.get('raw_file') and (run/f'agent_{source}'/r['raw_file']).exists()
                        if available:
                            with np.load(run/f'agent_{source}'/r['raw_file'],allow_pickle=False)as data:rgb=data['rgb'].copy();body_z=float(data['position'][2])
                            canvas[48:,source*480:(source+1)*480]=rgb[:,:,::-1]
                            text=f"drone_{source} seq={r['key'][-1]} z={body_z:.2f} age={(stamp-r['capture_ns'])/1e6:.0f}ms"
                            refs.append({'source':source,'key':r['key'],'capture_ns':r['capture_ns'],'raw_file':r['raw_file']})
                        else:text=f'drone_{source} NO SAVED ADOPTED INPUT';refs.append({'source':source,'missing':True})
                        cv2.putText(canvas,text,(source*480+5,42),cv2.FONT_HERSHEY_SIMPLEX,.45,(255,255,255),1)
                    cv2.putText(canvas,f'{name} t={t:.2f}s | adopted-input RGB; nearest past <=150ms, missing sample black',(5,18),cv2.FONT_HERSHEY_SIMPLEX,.5,(255,255,255),1)
                    writer.write(canvas);frames.append({'frame':frame_index,'time_ns':stamp,'sources':refs})
                    if frame_index==len(np.arange(begin,end,.1))//2:cv2.imwrite(str(out/(name+'.png')),canvas)
            finally:writer.release()
            subprocess.run(['ffmpeg','-v','error','-n','-i',str(temporary),'-c:v','libx264','-preset','fast','-crf','23','-pix_fmt','yuv420p','-movflags','+faststart',str(out/filename)],check=True)
            temporary.unlink()
            video_manifest.append({'file':filename,'fps':10,'start_s':begin,'end_s':end,'run':str(run),'frame_map':frames,'interpretation':'sensor montage, not synchronous hardware video; no fabricated missing imagery'})
        (out/'video_index.json').write_text(json.dumps(video_manifest,indent=2)+'\n')
    print(json.dumps({'status':'GENERATED','run_source_rows':len(aggregate),'video_clips':len(video_manifest),'D3_started':False}))

if __name__=='__main__':main()
