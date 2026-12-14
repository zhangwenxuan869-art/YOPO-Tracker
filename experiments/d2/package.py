"""Pack immutable D2 review evidence with per-member hashes, without overwriting old records."""
import argparse,hashlib,io,json,tarfile
from pathlib import Path
import numpy as np
from experiments.baseline_probe import sha256
from experiments.d0_reaudit.package import add_bytes,verify_archive


REUSE_ROOT=None

def archive(destination,files,metadata):
    if destination.exists():raise FileExistsError(destination)
    try:
        if REUSE_ROOT is not None and (REUSE_ROOT/destination.name).exists():
            cached=REUSE_ROOT/destination.name
            if cached.stat().st_size<95_000_000:
                verified=verify_archive(cached)
                with tarfile.open(cached,'r:xz')as reader:
                    saved=json.load(reader.extractfile('manifest.json'))['files']
                expected={name:(path.stat().st_size,sha256(path))for name,path in files}
                actual={entry['member']:(entry['bytes'],entry['sha256'])for entry in saved if entry['member']!='README.json'}
                if actual==expected:
                    import shutil
                    shutil.copyfile(cached,destination);verified.update(path=str(destination),archive=destination.name,reused_from=str(cached));return verified
    except (tarfile.TarError,EOFError,ValueError,OSError):
        pass  # incomplete prior attempt is never authoritative; regenerate in NEW destination
    entries=[]
    with tarfile.open(destination,'w:xz',preset=3)as tar:
        readme=(json.dumps(metadata,indent=2)+'\n').encode();add_bytes(tar,'README.json',readme)
        entries.append({'member':'README.json','bytes':len(readme),'sha256':hashlib.sha256(readme).hexdigest()})
        seen={'README.json','manifest.json'}
        for name,path in sorted(files):
            assert name not in seen and '..'not in Path(name).parts and not Path(name).is_absolute();seen.add(name)
            info=tarfile.TarInfo(name);info.size=path.stat().st_size;info.mode=0o644;info.mtime=0
            with path.open('rb')as f:tar.addfile(info,f)
            entries.append({'member':name,'bytes':info.size,'sha256':sha256(path)})
        add_bytes(tar,'manifest.json',(json.dumps({'schema':1,'files':entries},indent=2)+'\n').encode())
    if destination.stat().st_size>=95_000_000:raise ValueError('review archive exceeds predeclared Git-file ceiling; split without deleting this result: '+str(destination))
    result=verify_archive(destination);result['archive']=destination.name;return result


def compact_policy(source,destination):
    destination.parent.mkdir(parents=True,exist_ok=True)
    with source.open('rb')as reader,destination.open('xb')as writer:
        for raw in reader:
            record=json.loads(raw)
            record['original_row_sha256']=hashlib.sha256(raw).hexdigest()
            for field in ['before','after']:
                full=record[field]
                record[field]={'polynomials':full['polynomials'],'full_state_sha256':hashlib.sha256(json.dumps(full,sort_keys=True,separators=(',',':')).encode()).hexdigest()}
            writer.write((json.dumps(record,separators=(',',':'))+'\n').encode())
    return {'original_path':str(source),'original_bytes':source.stat().st_size,'original_sha256':sha256(source),'compact_sha256':sha256(destination),'scope':'all policy decisions and polynomial coefficients retained; duplicate model/EKF snapshots replaced by canonical state hashes; exact full states in callback prefixes and full originals on external disk'}

def main():
    p=argparse.ArgumentParser()
    for key in ['runtime','protocol','offline','out']:p.add_argument('--'+key,required=True)
    p.add_argument('--reuse-archives');p.add_argument('--parallel',type=int,default=1);a=p.parse_args();runtime=Path(a.runtime);protocol_root=Path(a.protocol);offline=Path(a.offline);out=Path(a.out);out.mkdir(parents=True,exist_ok=False)
    protocol=json.loads((protocol_root/'protocol.json').read_text());checks=json.loads((offline/'offline.json').read_text())
    assert protocol['status']=='RUNTIME_PROTOCOL_FINISHED_REQUIRES_METRIC_ACCEPTANCE'
    assert checks['status']=='CHECKS_FINISHED_REQUIRES_REVIEW_AND_PACKAGING'
    global REUSE_ROOT
    REUSE_ROOT=Path(a.reuse_archives)if a.reuse_archives else None
    from concurrent.futures import ThreadPoolExecutor
    executor=ThreadPoolExecutor(max_workers=max(1,min(a.parallel,4)))
    def pack(*args):return executor.submit(archive,*args)
    packages=[];compactions=[]
    def policy_file(path,label):return path  # full exact original logs; split by episode below
    # Complete metadata for ALL repeated episodes; no raw pixel arrays in these archives.
    for item in protocol['runs']:
        if 'mode'not in item:continue
        files=[];root=Path(item['path'])
        for path in root.rglob('*'):
            rel=path.relative_to(root)
            if path.is_file()and not set(rel.parts)&{'raw','callback_trace','__pycache__'}:files.append((str(rel),path))
        log=protocol_root/(item['name']+'.log')
        if log.exists():files.append(('parent_process.log',log))
        packages.append(pack(out/('metadata_'+item['name']+'.tar.xz'),files,{'mode':item['mode'],'run':item['name'],'scope':'complete exact original logs including full policy state snapshots, commands, world evaluation, resources and input hash indices; raw pixels/callback prefixes separate','protocol_sha256':sha256(protocol_root/'protocol.json')}))
    stability=protocol_root/'S3_stability_30min'
    # Split long-run metadata by source to keep public Git artifacts bounded.
    for section in ['common','agent_0','agent_1','agent_2']:
        files=[]
        for path in stability.rglob('*'):
            rel=path.relative_to(stability)
            own_source=rel.parts[0].startswith('agent_')
            if section=='common' and own_source:continue
            if section!='common' and rel.parts[0]!=section:continue
            if path.is_file()and not set(rel.parts)&{'raw','callback_trace','__pycache__'}:files.append((str(rel),policy_file(path,'S3_stability_30min/'+str(rel))))
        packages.append(pack(out/f'metadata_stability_{section}.tar.xz',files,{'scope':'full 30min runtime metadata including failed tracking phases; duration does not imply stable tracking','section':section,'raw_pixels':'full originals retained externally, review subset separately'}))
    for source in range(3):
        root=stability/f'agent_{source}';files=[('agent_'+str(source)+'/callback_trace/'+path.name,path)for path in (root/'callback_trace').iterdir()if path.is_file()]
        # Preserve the source policies too, for explicit NMS discrete checks.
        files.append((f'agent_{source}/policies.jsonl',root/'policies.jsonl'))
        packages.append(pack(out/f'continuous_callback_drone_{source}.tar.xz',files,{'source':source,'scope':'EXACT complete online callback prefix; raw CDR inputs, recorded clocks and five GPU outputs; explicit computed-candidate defer/activate events; never per-frame state injection','full_trace_sha256':sha256(root/'callback_trace/events.jsonl')}))
    # Fixed extraction rule: initial valid prefix, first-ground neighbourhood, uniform whole duration.
    maps=[]
    for source in range(3):
        rows=[json.loads(s)for s in (stability/f'agent_{source}/policies.jsonl').read_text().splitlines()]
        maps.append({r['cycle']:r for r in rows if r.get('raw_file')and(stability/f'agent_{source}'/r['raw_file']).exists()})
    cycles=sorted(set(maps[0])&set(maps[1])&set(maps[2]));assert len(cycles)>=10
    summary=json.loads((offline/'analyses/S3_stability_30min/summary.json').read_text());ground=[r['first_below03m_elapsed_s']for r in summary['sources']if r['first_below03m_elapsed_s']is not None]
    selected={cycles[i]for i in np.linspace(0,len(cycles)-1,min(12,len(cycles)),dtype=int)}
    selected.update(cycles[:8])
    if ground:
        center=int(min(ground)*10);neighbours=sorted(cycles,key=lambda x:abs(x-center))[:10];selected.update(neighbours)
    # Include every group used by the complete batch-size/permutation audit.
    dataset_root=Path(checks.get('dataset_root',str(offline/'dataset')))
    dataset_groups=json.loads((dataset_root/'groups.json').read_text())
    case_file=offline/'batch_identity/cases.json'
    if case_file.exists():
        cases=json.loads(case_file.read_text());selected.update(dataset_groups[i]['cycle']for i in {case['dataset_index']for case in cases})
    elif checks.get('batch_numeric_diagnostic'):
        diagnostic=json.loads(Path(checks['batch_numeric_diagnostic']['path']).read_text());selected.update(dataset_groups[r['group']]['cycle']for r in diagnostic['strict_failures'])
    groups=[];files=[]
    for cycle in sorted(selected):
        group=[]
        for source in range(3):
            record=maps[source][cycle];file=stability/f'agent_{source}'/record['raw_file'];member=f'cycle_{cycle:06d}/drone_{source}.npz'
            files.append((member,file));group.append({'source':source,'key':record['key'],'capture_ns':record['capture_ns'],'member':member,'sha256':sha256(file),'policy':record})
        groups.append({'cycle':cycle,'sources':group})
    index=out/'raw_review_groups.json';index.write_text(json.dumps({'groups':groups,'selection':'8 earliest common cycles +12 uniform common cycles +10 closest to first ground +all completed batch audit groups or all diagnosed strict numerical failure groups (B3 admission deferred); set union, no duplicate groups; error estimates use complete episodes, never this subset','grouping':'same nominal cycle; preserve each actual capture timestamp, not an exact-exposure claim','full_raw_root':str(stability)},indent=2)+'\n')
    for part in range(3):
        chosen_groups=groups[part::3];members={r['member']for g in chosen_groups for r in g['sources']}
        chosen_files=[(name,path)for name,path in files if name in members]
        chosen_files.append(('raw_review_groups.json',index))
        packages.append(pack(out/f'native_raw_three_source_review_{part+1}.tar.xz',chosen_files,{'genuine_groups_in_part':len(chosen_groups),'sources_per_group':3,'scope':'exact original NPZ bytes, RGB/depth, capture pose and own-state input, all five actual GPU outputs; no copied camera streams','selection_index':'raw_review_groups.json','part':part+1,'parts':3}))
    # Fault and reset evidence includes its complete original callback prefix.
    fault=runtime/'fault_loop_02'
    reset_events=[json.loads(v)for v in (fault/'scenario.jsonl').read_text().splitlines()if json.loads(v)['kind']=='reset']
    for section in ['common','agent_0','agent_1','agent_2']:
        files=[]
        for path in fault.rglob('*'):
            rel=path.relative_to(fault);own_source=rel.parts[0].startswith('agent_')
            if section=='common'and own_source:continue
            if section!='common'and rel.parts[0]!=section:continue
            if path.is_file()and not set(rel.parts)&{'raw','__pycache__'}:files.append((str(rel),path))
        if section!='common':
            source=int(section[-1]);records=[json.loads(v)for v in (fault/section/'policies.jsonl').read_text().splitlines()];selected_records={}
            for event in reset_events:
                before=[r for r in records if r['capture_ns']<event['wall_ns']][-2:]
                after=[r for r in records if r['capture_ns']>=event['wall_ns']+200_000_000][:2]
                for record in before+after:
                    if record.get('raw_file')and(fault/section/record['raw_file']).exists():selected_records[record['raw_file']]=record
            for rawfile in selected_records:files.append((section+'/'+rawfile,fault/section/rawfile))
        packages.append(pack(out/f'fault_reset_{section}.tar.xz',files,{'section':section,'scope':'exact fault/reset metadata, complete original callback prefix and last2 pre/first2 post200msguard raw adopted inputs, no fabricated missing side','condition':'earlier integration prototype, not the canonical100ms performance protocol; source and timestamps retained'}))
    # All static stages and D1 disputed raw CDR are small enough to supply completely.
    probe=runtime/'native_world_probe_02';files=[(str(p.relative_to(probe)),p)for p in probe.rglob('*')if p.is_file()]
    packages.append(pack(out/'native_world_geometry.tar.xz',files,{'scope':'all105 original probe NPZ, camera metadata, geometry observer and logs; all static stages retained'}))
    d1=offline/'d1_input_index';files=[(str(p.relative_to(d1)),p)for p in d1.rglob('*')if p.is_file()]
    packages.append(pack(out/'D1_complete_arrival_index.tar.xz',files,{'scope':'full original D1 evaluation input timing/hash/pose index, all strict decisions, startup-stale/reset disputed CDR; no fabricated historical raw images'}))
    (out/'metadata_scope.json').write_text(json.dumps({'state_snapshot_compaction_used':False,'scope':'all original policy state logs retained byte-for-byte; per-episode splitting keeps Git files below95MB; older compaction and oversize attempts remain external only'},indent=2)+'\n')
    packages=[future.result()for future in packages];executor.shutdown(wait=True)
    result={'status':'VERIFIED_LOCALLY_NOT_REMOTE','packages':packages,'genuine_raw_groups':len(groups),'all_raw_full_originals_external':True,'D3_started':False}
    (out/'packages.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))

if __name__=='__main__':main()
