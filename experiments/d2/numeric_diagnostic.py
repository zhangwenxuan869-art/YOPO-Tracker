"""Localize strict batch FP32 failures and compare precision/backend conditions, without changing tolerance."""
import argparse,json
from pathlib import Path
import numpy as np
from .benchmark import model,infer
from .input_cache import create,open_images


def main():
    p=argparse.ArgumentParser()
    for k in ['dataset','reference','repo','out']:p.add_argument('--'+k,required=True)
    a=p.parse_args();root=Path(a.out);root.mkdir(parents=True,exist_ok=False)
    owner=create(a.dataset,root/'cache.json');images,consumer=open_images(a.dataset,root/'cache.json')
    # Both handles here are in ONE owner process: re-register ownership after attach.
    from multiprocessing import resource_tracker
    resource_tracker.register(owner._name,'shared_memory')
    obs=np.load(Path(a.dataset)/'obs.npy',mmap_mode='r');keys=['endstate','target','cost','score','time'];refs={k:np.load(Path(a.reference)/(k+'.npy'),mmap_mode='r')for k in keys}
    failures=[];cases=[]
    try:
        import torch
        net=model(a.repo)
        for i in range(len(images)):
            z,_=infer(net,np.array(images[i]),np.array(obs[i]))
            for source in range(3):
                for k,value in zip(keys,z):
                    actual=value[source];expected=np.asarray(refs[k][i,source]);bad=abs(actual-expected)>1e-5+1e-4*abs(expected)
                    if bad.any():
                        locations=np.argwhere(bad)
                        failures.append({'group':i,'source':source,'head':k,'entries':[{'index':loc.tolist(),'single':float(expected[tuple(loc)]),'batch':float(actual[tuple(loc)]),'abs_error':float(abs(actual[tuple(loc)]-expected[tuple(loc)])),'limit':float(1e-5+1e-4*abs(expected[tuple(loc)]))}for loc in locations]})
            if i%500==0:print('scan',i,flush=True)
        groups=sorted({r['group']for r in failures})
        for condition in ['deterministic_cudnn','native_cuda']:
            torch.backends.cudnn.deterministic=True;torch.backends.cudnn.enabled=condition!='native_cuda'
            for i in groups:
                x=np.array(images[i]);o=np.array(obs[i]);batch,_=infer(net,x,o);singles=[infer(net,x[s:s+1],o[s:s+1])[0]for s in range(3)]
                cases.append({'condition':condition,'group':i,'versus_original_single_failures':sum(not np.allclose(v,np.asarray(refs[k][i]),atol=1e-5,rtol=1e-4)for k,v in zip(keys,batch)),'versus_same_backend_single_failures':sum(not np.allclose(v,np.concatenate([s[n]for s in singles]),atol=1e-5,rtol=1e-4)for n,v in enumerate(batch))})
        # Independent higher precision diagnosis on the identified samples only.
        torch.backends.cudnn.enabled=True;reference_net=model(a.repo).double();fp64=[]
        for i in groups:
            values,_=infer(reference_net,np.array(images[i],dtype='f8'),np.array(obs[i],dtype='f8'))
            for f in [r for r in failures if r['group']==i]:
                for entry in f['entries']:
                    truth=float(values[keys.index(f['head'])][(f['source'],*entry['index'])]);fp64.append({'group':i,'source':f['source'],'head':f['head'],'index':entry['index'],'fp64':truth,'single_FP32_error':abs(entry['single']-truth),'batch_FP32_error':abs(entry['batch']-truth)})
        result={'status':'DIAGNOSED_NOT_ACCEPTED','atol':1e-5,'rtol':1e-4,'strict_failures':failures,'backend_probes':cases,'higher_precision_probes':fp64,'source_weights_changed':False,'D3_started':False}
        (root/'diagnostic.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
    finally:
        consumer.close();owner.close();owner.unlink()

if __name__=='__main__':main()
