"""Canonical S1/P3/B3: private original contexts with in-process CUDA inference."""
import collections,json,queue,time,traceback,hashlib
from pathlib import Path
import numpy as np
from .actor import actor
from .service import buffers
from experiments.baseline_probe import load_policy
from experiments.d0_reaudit.trace import make_executor

class LocalQueue:
    def __init__(self):self.items=collections.deque()
    def put(self,value):self.items.append(value)
    def get_nowait(self):
        if not self.items:raise queue.Empty
        return self.items.popleft()

def direct_controller(sources,mode,repo,names,ready,gpu_ready,stop,origin,out,
                      full_samples,world_id,faults,trace_seconds,search_hold,pva_feedback=False):
    import torch,rclpy
    root=Path(out);label=mode if len(sources)>1 else f'{mode}_{sources[0]}'
    handles,arrays=buffers(names);requests=LocalQueue();responses=[LocalQueue() for _ in range(3)]
    engines=[];executors=[];batch_counter=0
    try:
        rclpy.init(args=[])
        for source in sources:
            engine=actor(source,repo,names,requests,responses[source],ready[source],stop,origin,out,full_samples,world_id,faults,trace_seconds,search_hold,standalone=False,pva_feedback=pva_feedback)
            engines.append(engine);executor=make_executor();executor.add_node(engine['node']);executors.append(executor)
        torch.set_num_threads(1);torch.backends.cuda.matmul.allow_tf32=False;torch.backends.cudnn.allow_tf32=False;torch.backends.cudnn.benchmark=False
        model,_=load_policy(repo,'cuda')
        with torch.inference_mode():
            for batch in ([1,2,3] if mode=='B3' else [1]):
                x=torch.zeros((batch,4,192,320),device='cuda');o=torch.zeros((batch,6,3,5),device='cuda')
                for _ in range(200):model(x,o)
        torch.cuda.synchronize();gpu_ready.set()
        with (root/(label+'_service.jsonl')).open('x') as log:
            while not stop.is_set():
                for executor,engine in zip(executors,engines):
                    executor.spin_once(timeout_sec=0);engine['step']()
                if not requests.items:
                    time.sleep(.0005);continue
                if mode=='B3':
                    distinct=len({j['source'] for j in requests.items})
                    if distinct<3 and time.time_ns()-requests.items[0]['enqueue_ns']<5_000_000:continue
                jobs=[requests.get_nowait()]
                if mode=='B3':
                    ids={jobs[0]['source']}
                    while requests.items and len(jobs)<3 and requests.items[0]['source'] not in ids:
                        job=requests.get_nowait();jobs.append(job);ids.add(job['source'])
                xs=[];os_=[];digests=[]
                for job in jobs:
                    source,slot=job['source'],job['slot']
                    if job['key'][0]!=world_id or job['key'][3]!=f'drone_{source}':raise ValueError('foreign in-process input')
                    x=arrays['image'][source,slot:slot+1].copy();o=arrays['obs'][source,slot:slot+1].copy()
                    digest=hashlib.sha256(x.tobytes()+o.tobytes()).hexdigest()
                    if digest!=job['input_digest']:raise ValueError('in-process input ownership changed')
                    xs.append(x);os_.append(o);digests.append(digest)
                xx=np.concatenate(xs);oo=np.concatenate(os_);start=time.time_ns();mono=time.perf_counter_ns()
                a,b,c=[torch.cuda.Event(enable_timing=True) for _ in range(3)]
                a.record();tx=torch.from_numpy(xx).cuda();to=torch.from_numpy(oo).cuda();b.record()
                with torch.inference_mode():outputs=model(tx,to)
                c.record();raw={k:v.cpu().numpy() for k,v in zip(['endstate','target','cost','score','time'],outputs)}
                torch.cuda.synchronize();end=time.time_ns();batch_counter+=1
                timing={'service_start_ns':start,'service_end_ns':end,'h2d_ms':a.elapsed_time(b),'forward_ms':b.elapsed_time(c),'service_wall_ms':(time.perf_counter_ns()-mono)/1e6,'batch_size':len(jobs),'batch_id':batch_counter,'backend':mode,'IPC':False}
                for row,job in enumerate(jobs):
                    result={'key':job['key'],'fingerprint':job['fingerprint'],'input_digest':digests[row],'cycle':job['cycle'],'slot':job['slot'],'outputs':{k:v[row:row+1].copy() for k,v in raw.items()},'queue_ms':(start-job['enqueue_ns'])/1e6,**timing}
                    responses[job['source']].put(result)
                    log.write(json.dumps({**job,**timing,'queue_ms':result['queue_ms']})+'\n')
                log.flush()
        (root/(label+'_peak.json')).write_text(json.dumps({'allocated_peak_bytes':torch.cuda.max_memory_allocated(),'reserved_peak_bytes':torch.cuda.max_memory_reserved(),'weight_owners':1,'source_contexts':sources,'dtype':'float32','tf32':False,'backend':mode},indent=2)+'\n')
    except BaseException:
        (root/(label+'_error.txt')).write_text(traceback.format_exc());raise
    finally:
        for engine in engines:engine['close']()
        if rclpy.ok():rclpy.try_shutdown()
        for handle in handles.values():handle.close()
