"""Full original D1 input/decision index, including RGB-D events omitted from the old review package."""
import argparse,csv,hashlib,json
from pathlib import Path
import numpy as np
from coop.sync import Synchronizer,SyncConfig
from coop.types import Message,Pose,Image
from experiments.d0_reaudit.cdr import CDR,image,odometry
from experiments.d0_reaudit.trace import read_blob


def digest(path):
    h=hashlib.sha256()
    with path.open('rb')as f:
        for chunk in iter(lambda:f.read(1024*1024),b''):h.update(chunk)
    return h.hexdigest()


def main():
    p=argparse.ArgumentParser();p.add_argument('--session',required=True);p.add_argument('--out',required=True);a=p.parse_args()
    session=Path(a.session);root=session/'evaluation';out=Path(a.out);out.mkdir(parents=True,exist_ok=False)
    events=[json.loads(s)for s in (root/'events.jsonl').read_text().splitlines()]
    assert events[-1]['kind']=='session_end' and events[-1]['clean']
    assert digest(root/'messages.bin')==events[-1]['data_sha256']
    resets=[]
    for e in events:
        if e.get('topic')=='/respawn' and CDR(read_blob(root,e['blob'])).scalar('B'):
            resets.append(e['dds_source_ns'] if e.get('dds_source_ns',0)>0 else e.get('callback_entry_wall_ns',e['wall_ns']))
    frames=[];epoch=0;applied=0;inputs=0;last_now=0;disputed=[]
    with (out/'inputs.jsonl').open('x')as index,(out/'decisions.jsonl').open('x')as decision:
        def emit(event):decision.write(json.dumps(event,separators=(',',':'))+'\n')
        sync=Synchronizer(session.name,config=SyncConfig(max_wait_ns=150_000_000),event_sink=emit)
        for e in events:
            topic=e.get('topic')
            if topic=='/respawn':
                if CDR(read_blob(root,e['blob'])).scalar('B'):
                    epoch+=1;sync.reset(epoch,resets[applied],world_epoch=epoch);applied+=1
                    index.write(json.dumps({'kind':'reset','event_seq':e['seq'],'source_generation':epoch,'world_epoch':epoch,'wall_ns':resets[applied-1]})+'\n')
                continue
            kind={'/drone_0/rgb':'rgb','/drone_0/depth':'depth','/drone_0/odom':'odom'}.get(topic)
            if kind is None:continue
            raw=read_blob(root,e['blob']);val=odometry(raw)if kind=='odom'else image(raw);t=val['stamp_ns'];capture_epoch=int(np.searchsorted(resets,t,side='right'))
            now=e.get('callback_entry_wall_ns',e['wall_ns']);last_now=max(last_now,now)
            payload=Pose(t,val['position'],val['quaternion_xyzw'],val['velocity'],val['pose_covariance'][:3,:3])if kind=='odom'else Image(val['encoding'],val['pixels'])
            message=Message(session.name,'drone_0',capture_epoch,e['seq'],kind,t,now,payload,world_epoch=capture_epoch)
            admitted=sync.push(message)
            row={'kind':kind,'event_seq':e['seq'],'topic':topic,'world_id':session.name,'source':'drone_0','source_generation':capture_epoch,'world_epoch':capture_epoch,'capture_ns':t,'arrival_ns':now,'dds_source_ns':e.get('dds_source_ns'),'dds_received_ns':e.get('dds_received_ns'),'cdr_sha256':e['blob']['sha256'],'cdr_bytes':len(raw),'admitted':admitted,'source_frame_id':val['frame_id']}
            if kind=='odom':row.update(position=val['position'].tolist(),quaternion=val['quaternion_xyzw'].tolist(),velocity=val['velocity'].tolist(),position_covariance=val['pose_covariance'][:3,:3].tolist())
            else:row.update(encoding=val['encoding'],width=val['width'],height=val['height'],pixels_sha256=hashlib.sha256(val['pixels'].tobytes()).hexdigest())
            index.write(json.dumps(row,separators=(',',':'))+'\n');inputs+=1
            for f in sync.drain(now):
                frames.append({'key':list(f.key),'capture_ns':f.rgb.capture_ns,'depth_ns':f.depth.capture_ns,'rgb_event_seq':f.rgb.seq,'depth_event_seq':f.depth.seq,'ready_ns':f.ready_ns,'bracket_ns':list(f.bracket_ns),'fingerprint':f.fingerprint,'position':f.pose.position.tolist(),'quaternion':f.pose.quaternion_xyzw.tolist()})
            if kind!='odom' and (abs(now-t)>100_000_000 or any(abs(t-r)<80_000_000 for r in resets)):
                path=out/'disputed_cdr'/f'{e["seq"]:08d}_{kind}.bin';path.parent.mkdir(exist_ok=True);path.write_bytes(raw)
                disputed.append({'file':str(path.relative_to(out)),'event_seq':e['seq'],'sha256':hashlib.sha256(raw).hexdigest()})
        sync.drain(last_now+1_000_000_000,force=True)
    assert len(frames)==530,len(frames)
    assert all(v['balanced']for v in sync.accounting().values())
    (out/'frames.json').write_text(json.dumps(frames,indent=2)+'\n')
    result={'status':'PASS','source_events_sha256':digest(root/'events.jsonl'),'source_messages_sha256':events[-1]['data_sha256'],'input_events':inputs,'strict_pairs':len(frames),'actual_resets':applied,'stats':dict(sync.stats),'accounting':sync.accounting(),'disputed_raw_cdr':disputed,'scope':'complete arrival/source/reset metadata and actual content hashes; all sensor bytes read for this audit; only startup-stale/reset-neighbourhood raw images included here; full policy callback package remains in D1','software_source_time_not_hardware_exposure':True,'D3_started':False}
    (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({k:v for k,v in result.items()if k!='disputed_raw_cdr'},indent=2))

if __name__=='__main__':main()
