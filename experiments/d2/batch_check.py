"""GPU FP32 batch-size and source-permutation audit on genuine distinct input groups."""
import argparse, hashlib, itertools, json
from pathlib import Path
import numpy as np
from coop.adapter import Adapter, Bundle
from coop.types import Pose
from experiments.d0_reaudit.ekf import LegacyEKF
from experiments.d0_reaudit.trace import decode
from .benchmark import infer, model

KEYS = ['endstate', 'target', 'cost', 'score', 'time']


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--dataset', required=True); p.add_argument('--repo', required=True)
    p.add_argument('--reference', required=True);p.add_argument('--image-cache'); p.add_argument('--out', required=True)
    a = p.parse_args(); root = Path(a.out); root.mkdir(parents=True, exist_ok=False)
    data = Path(a.dataset)
    from .input_cache import open_images
    images,cache_handle = open_images(data,a.image_cache); obs = np.load(data/'obs.npy', mmap_mode='r')
    poses = np.load(data/'poses.npy', mmap_mode='r'); states = json.loads((data/'states.json').read_text())
    refs = {k: np.load(Path(a.reference)/(k+'.npy'), mmap_mode='r') for k in KEYS}
    # Deterministic temporal coverage plus score-threshold neighbourhoods, no outcome filtering.
    indices = set(np.linspace(0, len(images)-1, min(24,len(images)), dtype=int).tolist())
    proximity = np.min(np.abs(np.asarray(refs['score'])-.9), axis=tuple(range(1,refs['score'].ndim)))
    indices.update(np.argsort(proximity)[:min(16,len(images))].tolist())
    net = model(a.repo)
    for size in [1,2,3]:
        for _ in range(20): infer(net, np.zeros((size,4,192,320),'f4'), np.zeros((size,6,3,5),'f4'))
    cases=[]; maxima={k:0. for k in KEYS}; failures=masks=choices=0; decode_max=0.
    for index in sorted(indices):
        input_hashes = [hashlib.sha256(images[index,i].tobytes()+obs[index,i].tobytes()).hexdigest() for i in range(3)]
        assert len(set(input_hashes)) == 3, 'three source inputs must actually differ'
        for size in [1,2,3]:
            for order in itertools.permutations(range(3), size):
                z,_=infer(net,np.array(images[index,list(order)],copy=True),np.array(obs[index,list(order)],copy=True))
                case_failure=False;case_mask=False;case_choice=False
                for row,source in enumerate(order):
                    actual={k:v[row:row+1] for k,v in zip(KEYS,z)}
                    expected={k:np.array(refs[k][index,source:source+1],copy=True) for k in KEYS}
                    for k in KEYS:
                        maxima[k]=max(maxima[k],float(np.max(abs(actual[k]-expected[k]))))
                        case_failure |= not np.allclose(actual[k],expected[k],atol=1e-5,rtol=1e-4)
                    case_mask |= not np.array_equal(actual['score']>.9,expected['score']>.9)
                    pose=Pose(1,poses[index,source,:3],poses[index,source,3:7],poses[index,source,7:10]);props=[];selected=[]
                    for tensors in [expected,actual]:
                        prop=Adapter().decode_all(Bundle(tensors,'fixed-replay',f'drone_{source}',0,index,1),pose,1,temporal_mode='legacy_recorded_pose');props.append(prop)
                        ekf=LegacyEKF();saved=decode(states[index][source])
                        for key in ['x','Sigma','anchor','blind_time','lost_time','lost','hits']:setattr(ekf,key,saved[key])
                        selected.append(ekf.step(prop.target_world.T,prop.costs,prop.scores))
                    case_choice |= selected[0]!=selected[1]
                    decode_max=max(decode_max,float(np.max(abs(props[0].target_world-props[1].target_world))),float(np.max(abs(props[0].endstate_world_pva-props[1].endstate_world_pva))))
                failures+=int(case_failure);masks+=int(case_mask);choices+=int(case_choice)
                cases.append({'dataset_index':index,'batch_size':size,'source_order':list(order),'allclose':not case_failure,'mask_equal':not case_mask,'fixed_history_choice_equal':not case_choice})
    result={'status':'PASS' if failures==masks==choices==0 else 'FAIL','dtype':'GPU float32','tf32':False,'groups':len(indices),'cases':len(cases),'genuine_distinct_inputs':True,'sizes':[1,2,3],'all_ordered_subsets':True,'max_abs':maxima,'allclose_failures':failures,'mask_flips':masks,'fixed_history_choice_flips':choices,'all_grid_max_abs':decode_max,'limits':'fixed single-step histories; full callback command replay is a separate check','D3_started':False}
    (root/'cases.json').write_text(json.dumps(cases,indent=2)+'\n');(root/'summary.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
    if cache_handle is not None:cache_handle.close()
    return int(result['status']!='PASS')

if __name__=='__main__':raise SystemExit(main())
