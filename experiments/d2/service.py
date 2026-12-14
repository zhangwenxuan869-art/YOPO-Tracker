"""One CUDA owner for S3, with bounded shared-memory slots and tagged responses."""
import os,time,queue,traceback,hashlib
import numpy as np
from multiprocessing import shared_memory

SHAPES={'image':(3,2,4,192,320),'obs':(3,2,6,3,5)}
def buffers(names):
    handles={k:shared_memory.SharedMemory(name=v) for k,v in names.items()}
    return handles,{k:np.ndarray(SHAPES[k],dtype='f4',buffer=v.buf) for k,v in handles.items()}

def gpu_service(repo,names,requests,responses,ready,stop,out,faults=False,world_id=None):
    import json
    from pathlib import Path
    from experiments.baseline_probe import load_policy
    import torch
    torch.set_num_threads(1);torch.backends.cuda.matmul.allow_tf32=False;torch.backends.cudnn.allow_tf32=False
    torch.backends.cudnn.benchmark=False
    root=Path(out);root.mkdir(parents=True,exist_ok=True)
    handles,arrays=buffers(names)
    try:
        model,_=load_policy(repo,'cuda');x=torch.zeros((1,4,192,320),device='cuda');obs=torch.zeros((1,6,3,5),device='cuda')
        with torch.inference_mode():
            for _ in range(200):model(x,obs)
        torch.cuda.synchronize();ready.set()
        previous={}
        with (root/'gpu_service.jsonl').open('x') as log:
            while not stop.is_set():
                try:job=requests.get(timeout=.05)
                except queue.Empty:continue
                if job is None:break
                source,slot=job['source'],job['slot']
                if len(job['key'])!=5 or job['key'][3]!=f'drone_{source}' or (world_id is not None and job['key'][0]!=world_id):raise ValueError('foreign inference request')
                start=time.time_ns();mono=time.perf_counter_ns()
                if faults and job['cycle'] in [198,398]:time.sleep(.35)
                local_x=arrays['image'][source,slot:slot+1].copy();local_o=arrays['obs'][source,slot:slot+1].copy()
                digest=hashlib.sha256(local_x.tobytes()+local_o.tobytes()).hexdigest()
                if digest!=job['input_digest']:raise ValueError('shared input ownership corruption')
                a=torch.cuda.Event(enable_timing=True);b=torch.cuda.Event(enable_timing=True);c=torch.cuda.Event(enable_timing=True)
                a.record();xx=torch.from_numpy(local_x).cuda();oo=torch.from_numpy(local_o).cuda();b.record()
                with torch.inference_mode():result=model(xx,oo)
                c.record();z={k:v.cpu().numpy() for k,v in zip(['endstate','target','cost','score','time'],result)}
                torch.cuda.synchronize();end=time.time_ns()
                timings={'service_start_ns':start,'service_end_ns':end,'h2d_ms':a.elapsed_time(b),'forward_ms':b.elapsed_time(c),'service_wall_ms':(time.perf_counter_ns()-mono)/1e6,'queue_ms':(start-job['enqueue_ns'])/1e6}
                packet={'key':job['key'],'fingerprint':job['fingerprint'],'input_digest':digest,'cycle':job['cycle'],'slot':slot,'outputs':z,**timings}
                if faults and 60<=job['cycle']<=65:
                    wrong=dict(packet);wrong['fingerprint']='injected_wrong_fingerprint';responses[source].put(wrong)
                    wrong=dict(packet);wrong['slot']=1-slot;responses[source].put(wrong)
                    wrong=dict(packet);wrong['input_digest']='injected_wrong_input';responses[source].put(wrong)
                    if source in previous:responses[source].put(previous[source])
                    time.sleep(.002)
                responses[source].put(packet);previous[source]=packet
                log.write(json.dumps({**{k:v for k,v in job.items() if k not in ['image','obs']},**timings})+'\n');log.flush()
        (root/'gpu_peak.json').write_text(json.dumps({'pid':os.getpid(),'weight_owners':1,'allocated_peak_bytes':torch.cuda.max_memory_allocated(),'reserved_peak_bytes':torch.cuda.max_memory_reserved(),'tf32':False,'dtype':'float32'},indent=2)+'\n')
    except BaseException:
        (root/'gpu_error.txt').write_text(traceback.format_exc());raise
    finally:
        for h in handles.values():h.close()
