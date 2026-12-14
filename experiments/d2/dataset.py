"""Stream genuine same-run three-source input triplets to mmap, without RAM-sized copies."""
import argparse,json,hashlib
from pathlib import Path
import numpy as np
from experiments.d0_reaudit.math import preprocess

def main():
    p=argparse.ArgumentParser();p.add_argument('--runs',nargs='+',required=True);p.add_argument('--out',required=True);p.add_argument('--limit',type=int,default=2200);a=p.parse_args()
    out=Path(a.out);out.mkdir(exist_ok=False,parents=True);selected=[]
    for path in a.runs:
        run=Path(path);maps=[]
        for source in range(3):
            docs=[json.loads(s)for s in (run/f'agent_{source}/policies.jsonl').read_text().splitlines()]
            maps.append({r['cycle']:r for r in docs if r.get('raw_file') and (run/f'agent_{source}'/r['raw_file']).exists()})
        for cycle in sorted(set(maps[0])&set(maps[1])&set(maps[2])):
            rec=[m[cycle] for m in maps]
            if len({r['key'][0] for r in rec})!=1:raise ValueError('different world instances')
            if len({r['key'][1] for r in rec})!=1:continue
            selected.append((run,cycle,rec))
            if len(selected)>=a.limit:break
        if len(selected)>=a.limit:break
    if len(selected)<20:raise ValueError('insufficient genuine triplets')
    n=len(selected);keys=['endstate','target','cost','score','time']
    images=np.lib.format.open_memmap(out/'images.npy',mode='w+',dtype='f4',shape=(n,3,4,192,320))
    obs=np.lib.format.open_memmap(out/'obs.npy',mode='w+',dtype='f4',shape=(n,3,6,3,5))
    poses=np.lib.format.open_memmap(out/'poses.npy',mode='w+',dtype='f8',shape=(n,3,10))
    raw0=selected[0][0]/'agent_0'/selected[0][2][0]['raw_file']
    with np.load(raw0,allow_pickle=False) as data:
        refs={k:np.lib.format.open_memmap(out/('recorded_'+k+'.npy'),mode='w+',dtype='f4',shape=(n,3,*data['output_'+k].shape[1:])) for k in keys}
    groups=[];states=[]
    for index,(run,cycle,records) in enumerate(selected):
        group=[];saved=[]
        for source,record in enumerate(records):
            file=run/f'agent_{source}'/record['raw_file']
            with np.load(file,allow_pickle=False) as data:
                x=preprocess({'pixels':data['rgb'],'encoding':'rgb8'},{'pixels':data['depth'],'encoding':'16UC1'})
                images[index,source]=x[0];obs[index,source]=data['input_obs'][0];poses[index,source]=np.r_[data['position'],data['quaternion'],data['velocity']]
                for key in keys:refs[key][index,source]=data['output_'+key][0]
                group.append({'source':source,'key':record['key'],'capture_ns':record['capture_ns'],'raw_sha256':hashlib.sha256(file.read_bytes()).hexdigest(),'input_sha256':hashlib.sha256(x.tobytes()+data['input_obs'].tobytes()).hexdigest()})
                saved.append(record['before']['ekf'])
        groups.append({'run':str(run),'cycle':cycle,'inputs':group});states.append(saved)
        if index%200==0:print(index,'/',n,flush=True)
    for array in [images,obs,poses,*refs.values()]:array.flush()
    (out/'groups.json').write_text(json.dumps(groups,indent=2)+'\n');(out/'states.json').write_text(json.dumps(states,separators=(',',':'))+'\n')
    def digest(path):
        h=hashlib.sha256()
        with path.open('rb') as f:
            for chunk in iter(lambda:f.read(1024*1024),b''):h.update(chunk)
        return h.hexdigest()
    (out/'manifest.json').write_text(json.dumps({'groups':n,'genuine_triplets':True,'world_and_source_identity_checked':True,'temporal_group':'same nominal planning cycle; individual original capture timestamps retained','looping_policy':'explicit replay epoch and filter-state reset; never count as fresh online observations','storage':'streamed mmap','files':{p.name:{'bytes':p.stat().st_size,'sha256':digest(p)} for p in out.iterdir() if p.is_file()}},indent=2)+'\n')
    print('genuine triplets',n)
if __name__=='__main__':main()
