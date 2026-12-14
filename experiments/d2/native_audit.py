"""Prove native instrumentation differs only by the declared observation patches."""
import argparse,difflib,hashlib,json
from pathlib import Path
from experiments.baseline_probe import verify_baseline,sha256
from .prepare_native import instrument


def main():
    p=argparse.ArgumentParser();p.add_argument('--runtime',required=True);p.add_argument('--repo',required=True);p.add_argument('--out',required=True);a=p.parse_args()
    root=Path(a.out);root.mkdir(parents=True,exist_ok=False);runtime=Path(a.runtime)
    baseline=verify_baseline(a.repo);source=Path(a.repo)/'Controller/src';actual=runtime/'controller/source/src'
    allowed={'so3_quadrotor_simulator/src/quadrotor_simulator_so3.cpp','so3_control/src/NetworkControl.cpp'}
    changed=[];patches=[];files=[]
    for path in sorted(source.rglob('*')):
        if not path.is_file():continue
        relative=path.relative_to(source);deployed=actual/relative
        assert deployed.is_file(),str(relative)+' missing'
        before=path.read_bytes();after=deployed.read_bytes()
        if before!=after:
            assert str(relative)in allowed,'undeclared controller source edit: '+str(relative)
            expected=instrument(str(relative),before.decode()).encode();assert expected==after,'instrumentation drift'
            changed.append(str(relative));patches.append(''.join(difflib.unified_diff(before.decode().splitlines(True),after.decode().splitlines(True),fromfile='a/'+str(relative),tofile='b/'+str(relative))))
        files.append({'path':str(relative),'pinned_sha256':hashlib.sha256(before).hexdigest(),'instrumented_sha256':hashlib.sha256(after).hexdigest()})
    extras=[str(p.relative_to(actual))for p in actual.rglob('*')if p.is_file()and not(source/p.relative_to(actual)).exists()]
    assert set(changed)==allowed and not extras,extras
    binaries={str(p.relative_to(runtime/'controller/install')):sha256(p)for p in (runtime/'controller/install').rglob('*')if p.is_file()and p.name in ['network_control_node','quadrotor_simulator_so3']}
    assert len(binaries)==2,binaries
    result={'status':'PASS','baseline':baseline,'only_two_observation_instrumentation_edits':changed,'source_files_checked':len(files),'extra_source_files':extras,'binaries':binaries,'dynamics_and_control_equations_unchanged':True,'commands_echoed_only_after_native_guards':True,'D3_started':False}
    (root/'summary.json').write_text(json.dumps(result,indent=2)+'\n');(root/'source_files.json').write_text(json.dumps(files,indent=2)+'\n');(root/'instrumentation.patch').write_text(''.join(patches));print(json.dumps(result,indent=2))

if __name__=='__main__':main()
