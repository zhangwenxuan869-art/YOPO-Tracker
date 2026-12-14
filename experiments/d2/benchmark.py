"""S1/P3/S3/B3 fixed-input replay; this is not live capture-to-controller timing."""
import argparse,hashlib,json,multiprocessing as mp,os,queue,time,traceback,subprocess
from pathlib import Path
from multiprocessing import shared_memory
import numpy as np
from coop.adapter import Adapter,Bundle
from coop.types import Pose
from experiments.d0_reaudit.ekf import LegacyEKF
from experiments.d0_reaudit.trace import decode
from .service import SHAPES,buffers

def model(repo):
    import torch
    from experiments.baseline_probe import load_policy
    torch.set_num_threads(1);torch.backends.cuda.matmul.allow_tf32=False;torch.backends.cudnn.allow_tf32=False;torch.backends.cudnn.benchmark=False
    return load_policy(repo,'cuda')[0]
def infer(net,x,o):
    import torch
    tick=time.perf_counter_ns();a,b,c=[torch.cuda.Event(enable_timing=True) for _ in range(3)]
    a.record();xx=torch.from_numpy(x).cuda();oo=torch.from_numpy(o).cuda();b.record()
    with torch.inference_mode():z=net(xx,oo)
    c.record();values=[v.cpu().numpy() for v in z];torch.cuda.synchronize()
    return values,{'wall_ms':(time.perf_counter_ns()-tick)/1e6,'h2d_ms':a.elapsed_time(b),'forward_ms':b.elapsed_time(c)}
def worker(repo,names,request,response,ready,stop,out):
    handles,arrays=buffers(names)
    try:
        net=model(repo)
        for _ in range(200):infer(net,np.zeros((1,4,192,320),'f4'),np.zeros((1,6,3,5),'f4'))
        ready.set()
        while not stop.is_set():
            try:job=request.get(timeout=.05)
            except queue.Empty:continue
            source=job['source'];x=arrays['image'][source,0:1].copy();o=arrays['obs'][source,0:1].copy()
            assert hashlib.sha256(x.tobytes()+o.tobytes()).hexdigest()==job['input_digest']
            z,timing=infer(net,x,o);response.put({'source':source,'step':job['step'],'values':z,'timing':timing,'digest':job['input_digest']})
        import torch
        Path(out).write_text(json.dumps({'pid':os.getpid(),'allocated_peak':torch.cuda.max_memory_allocated(),'reserved_peak':torch.cuda.max_memory_reserved()},indent=2)+'\n')
    except BaseException:Path(out+'.error').write_text(traceback.format_exc());raise
    finally:
        for h in handles.values():h.close()

def main():
    p=argparse.ArgumentParser();p.add_argument('--mode',choices=['S1','P3','S3','B3'],required=True);p.add_argument('--dataset',required=True);p.add_argument('--repo',required=True);p.add_argument('--out',required=True);p.add_argument('--reference');p.add_argument('--image-cache');p.add_argument('--cycles',type=int,default=2000);p.add_argument('--warmup',type=int,default=200);a=p.parse_args()
    root=Path(a.out);root.mkdir(exist_ok=False,parents=True);data=Path(a.dataset)
    from .input_cache import open_images
    images,image_handle=open_images(data,a.image_cache);obs=np.load(data/'obs.npy',mmap_mode='r');poses=np.load(data/'poses.npy',mmap_mode='r');states=json.loads((data/'states.json').read_text());keys=['endstate','target','cost','score','time']
    references={k:np.load(Path(a.reference)/(k+'.npy'),mmap_mode='r') for k in keys} if a.reference else {k:np.load(data/('recorded_'+k+'.npy'),mmap_mode='r') for k in keys}
    ctx=mp.get_context('spawn');stop=ctx.Event();children=[];handles={};arrays={};requests=[];response=None;net=None
    try:
        if a.mode in ['S1','B3']:
            net=model(a.repo)
            for batch in ([1,2,3] if a.mode=='B3' else [1]):
                for _ in range(200):infer(net,np.zeros((batch,4,192,320),'f4'),np.zeros((batch,6,3,5),'f4'))
        else:
            handles={k:shared_memory.SharedMemory(create=True,size=int(np.prod(s))*4) for k,s in SHAPES.items()};names={k:v.name for k,v in handles.items()};arrays={k:np.ndarray(SHAPES[k],dtype='f4',buffer=v.buf) for k,v in handles.items()};response=ctx.Queue(6)
            for n in range(3 if a.mode=='P3' else 1):
                request=ctx.Queue(6);ready=ctx.Event();requests.append(request)
                proc=ctx.Process(target=worker,args=(a.repo,names,request,response,ready,stop,str(root/f'worker_{n}_peak.json')));proc.start();children.append((proc,ready))
            for proc,ready in children:
                until=time.monotonic()+90
                while not ready.wait(.05):
                    if proc.exitcode is not None or time.monotonic()>until:raise RuntimeError('GPU worker failed during startup')
        maxima={k:0. for k in keys};mask_flips=raw_choice_flips=nms_choice_flips=0;allclose_failures=0;decoder_max=0.;trace=[];write_reference={k:np.zeros_like(references[k]) for k in keys} if a.mode=='S1' else None;ref_seen=set();loops=0;resources=[];next_resource=0.
        import psutil
        watchers={pid:psutil.Process(pid)for pid in [os.getpid(),*[proc.pid for proc,_ in children]]}
        overall_start=time.perf_counter_ns()
        for step in range(a.warmup+a.cycles):
            index=step%len(images);loops+=int(index==0 and step>0);prepare_start=time.perf_counter_ns();xx=np.array(images[index],copy=True);oo=np.array(obs[index],copy=True);prepare_ms=(time.perf_counter_ns()-prepare_start)/1e6;tick=time.perf_counter_ns()
            result=[];timings=[]
            if a.mode=='B3':
                z,t=infer(net,xx,oo);result=[{k:v[i:i+1].copy() for k,v in zip(keys,z)} for i in range(3)];timings=[t]
            elif a.mode=='S1':
                for i in range(3):
                    z,t=infer(net,xx[i:i+1],oo[i:i+1]);result.append(dict(zip(keys,z)));timings.append(t)
            else:
                for i in range(3):
                    arrays['image'][i,0]=xx[i];arrays['obs'][i,0]=oo[i]
                    (requests[i] if a.mode=='P3' else requests[0]).put({'source':i,'step':step,'input_digest':hashlib.sha256(xx[i:i+1].tobytes()+oo[i:i+1].tobytes()).hexdigest()})
                result=[None]*3
                seen=set()
                for _ in range(3):
                    row=response.get(timeout=30);source=row['source']
                    assert row['step']==step and source in range(3) and source not in seen
                    assert row['digest']==hashlib.sha256(xx[source:source+1].tobytes()+oo[source:source+1].tobytes()).hexdigest()
                    seen.add(source);result[source]=dict(zip(keys,row['values']));timings.append(row['timing'])
            network_wall=(time.perf_counter_ns()-tick)/1e6;decode_start=time.perf_counter_ns()
            for source,z in enumerate(result):
                expected={k:np.array(references[k][index,source:source+1],copy=True) for k in keys}
                same=True
                for k in keys:
                    maxima[k]=max(maxima[k],float(np.max(abs(z[k]-expected[k]))));same &=bool(np.allclose(z[k],expected[k],atol=1e-5,rtol=1e-4))
                    if write_reference is not None:write_reference[k][index,source]=z[k][0]
                allclose_failures+=not same
                mask_flips+=not np.array_equal(z['score']>.9,expected['score']>.9)
                def rawid(v):
                    ids=np.flatnonzero(v['score'].ravel()>.9);return int(ids[np.argmin(v['cost'].ravel()[ids])]) if len(ids) else -1
                raw_choice_flips+=rawid(z)!=rawid(expected)
                pose=Pose(1,poses[index,source,:3],poses[index,source,3:7],poses[index,source,7:10])
                proposals=[]
                for tensors in [expected,z]:
                    prop=Adapter().decode_all(Bundle(tensors,'fixed-replay',f'drone_{source}',0,index,1),pose,1,temporal_mode='legacy_recorded_pose');proposals.append(prop)
                decoder_max=max(decoder_max,float(np.max(abs(proposals[0].target_world-proposals[1].target_world))),float(np.max(abs(proposals[0].endstate_world_pva-proposals[1].endstate_world_pva))))
                choices=[]
                for prop in proposals:
                    ekf=LegacyEKF();saved=decode(states[index][source])
                    for k in ['x','Sigma','anchor','blind_time','lost_time','lost','hits']:setattr(ekf,k,saved[k])
                    choices.append(ekf.step(prop.target_world.T,prop.costs,prop.scores))
                nms_choice_flips+=choices[0]!=choices[1]
            ref_seen.add(index);end=time.perf_counter_ns()
            if step>=a.warmup:trace.append({'cycle':step-a.warmup,'dataset_index':index,'input_prepare_ms':prepare_ms,'replay_epoch':step//len(images),'network_and_transport_ms':network_wall,'decode_and_fixed_state_nms_ms':(end-decode_start)/1e6,'total_replay_ms':(end-tick)/1e6,'gpu_forward_max_ms':max(t['forward_ms'] for t in timings),'gpu_h2d_max_ms':max(t['h2d_ms'] for t in timings)})
            # Sampling is outside the individual-cycle latency window, and is
            # included in the overall benchmark elapsed time reported separately.
            if time.monotonic()>=next_resource:
                next_resource=time.monotonic()+1;process_resources={}
                for pid,process in watchers.items():
                    try:memory=process.memory_full_info();process_resources[str(pid)]={'rss':memory.rss,'pss':getattr(memory,'pss',None),'cpu_percent':process.cpu_percent()}
                    except psutil.Error:pass
                query=subprocess.run(['nvidia-smi','--query-gpu=utilization.gpu,memory.used,temperature.gpu,clocks.sm,clocks_event_reasons.active,clocks_event_reasons.sw_thermal_slowdown,clocks_event_reasons.hw_thermal_slowdown,clocks_event_reasons.sw_power_cap,clocks_event_reasons.hw_power_brake_slowdown','--format=csv,noheader,nounits'],capture_output=True,text=True,timeout=2)
                resources.append({'cycle_including_warmup':step,'wall_ns':time.time_ns(),'elapsed_s':(time.perf_counter_ns()-overall_start)/1e9,'processes':process_resources,'gpu_csv':query.stdout.strip(),'gpu_query_status':query.returncode,'gpu_query_error':query.stderr.strip()})
            if step%500==0:print(a.mode,step,'/',a.warmup+a.cycles,flush=True)
        benchmark_elapsed=(time.perf_counter_ns()-overall_start)/1e9
        (root/'resources.json').write_text(json.dumps(resources,indent=2)+'\n')
        if write_reference is not None:
            reference_root=root/'reference';reference_root.mkdir()
            # Fill any genuine dataset rows not encountered in this timing repetition.
            for index in sorted(set(range(len(images)))-ref_seen):
                for source in range(3):
                    z,_=infer(net,np.array(images[index,source:source+1],copy=True),np.array(obs[index,source:source+1],copy=True))
                    for k,v in zip(keys,z):write_reference[k][index,source]=v[0]
            for k,v in write_reference.items():np.save(reference_root/(k+'.npy'),v)
        if net is not None:
            import torch
            (root/'local_peak.json').write_text(json.dumps({'allocated_peak':torch.cuda.max_memory_allocated(),'reserved_peak':torch.cuda.max_memory_reserved(),'model_owners':1},indent=2)+'\n')
        import csv
        with (root/'cycles.csv').open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(trace[0]));w.writeheader();w.writerows(trace)
        def quant(v):return dict(zip(['p50','p95','p99','max'],map(float,np.percentile(v,[50,95,99,100]))))
        summary={'mode':a.mode,'status':'MEASURED','stable_cycles':len(trace),'warmup_cycles':a.warmup,'genuine_input_triplets':len(images),'explicit_replay_boundaries':loops,'live_fresh_plan_rate':None,'input_storage':'preloaded volatile RAM' if a.image_cache else 'external mmap prepared outside cycle timer','input_preparation_excluded_from_inference_timing':True,'scope':'fixed same inputs and frozen single-step filter histories; no-render replay, not a stateful flight success or capture-to-controller result','dtype':'GPU float32','tf32':False,'all_heads_max_abs':maxima,'allclose_failed_samples':allclose_failures,'score_mask_flips':mask_flips,'raw_choice_flips':raw_choice_flips,'frozen_nms_selection_or_acceptance_flips':nms_choice_flips,'all_grid_max_abs':decoder_max,'overall_elapsed_s_including_warmup_and_resource_sampling':benchmark_elapsed,'resource_sampling_outside_individual_cycle_timing':True,'replay_total_ms':quant([r['total_replay_ms'] for r in trace]),'D3_started':False}
        (root/'summary.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps(summary,indent=2))
    finally:
        stop.set()
        for proc,_ in children:
            proc.join(timeout=10)
            if proc.is_alive():proc.terminate();proc.join()
        for h in handles.values():h.close();h.unlink()
        if image_handle is not None:image_handle.close()
if __name__=='__main__':main()
