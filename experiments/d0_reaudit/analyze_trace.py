"""Independently audit full input streams, truth coverage and strict alignment."""
import argparse,json,hashlib,csv
from pathlib import Path
import numpy as np
from .trace import read_blob,read_array
from .cdr import image,odometry,CDR
from coop.truth import bracket
from collections import Counter
from coop.types import Message,Pose,Image as SensorImage
from coop.sync import Synchronizer,SyncConfig
from experiments.baseline_probe import write_json,load_policy
from .math import preprocess
from .full import summary

def stream(root):
    e=[json.loads(s) for s in (Path(root)/"events.jsonl").read_text().splitlines()]
    assert e[-1]["kind"]=="session_end" and e[-1]["clean"]
    assert hashlib.sha256((Path(root)/"messages.bin").read_bytes()).hexdigest()==e[-1]["data_sha256"]
    return e

def truth_coverage(primary,evaluation):
    starts=[e for e in primary if e["kind"]=="callback_begin" and e["method"]=="callback_images"]
    if starts:
        # Argument ordering is exactly the original depth,rgb callback.
        times=[image(read_blob(truth_coverage.policy_root,e["arguments"][1]["blob"]))["stamp_ns"] for e in starts]
    else:times=[e["capture_ns"] for e in primary if e["kind"]=="diagnostic_frame"]
    coverage={};resets=sorted(e.get("dds_source_ns",e["wall_ns"]) for e in evaluation if e.get("topic")=="/respawn")
    for topic in ("/character_0/odom","/drone_0/odom"):
        t=np.array(sorted({e["sender_header_ns"] for e in evaluation if e.get("topic")==topic}),dtype=np.int64)
        matched=0;gaps=[];reasons=Counter();missing_frames=[]
        for ordinal,stamp in enumerate(times):
            result,reason=bracket(t,stamp,resets,150_000_000 if topic=="/character_0/odom" else 40_000_000)
            if result is None:reasons[reason]+=1;missing_frames.append(ordinal);continue
            lo,hi,_=result;matched+=1;gaps.append((int(t[hi])-int(t[lo]))/1e6)
        coverage[topic]={"n_frames":len(times),"matched":matched,"fraction":matched/len(times) if times else 0,
                         "first_before_frame":bool(len(t) and t[0]<=min(times)),
                         "last_after_frame":bool(len(t) and t[-1]>=max(times)),
                         "bracket_span_ms":summary(gaps),"missing_frame_indices":missing_frames,"missing_reasons":dict(reasons)}
    return coverage

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--session",required=True);p.add_argument("--out",required=True)
    p.add_argument("--repo",required=True);p.add_argument("--forward-checks",type=int,default=120)
    args=p.parse_args(argv);root=Path(args.session);out=Path(args.out);out.mkdir(exist_ok=False,parents=True)
    policy_root=root/"policy";evaluation_root=root/"evaluation"
    primary=stream(policy_root);evaluation=stream(evaluation_root)
    truth_coverage.policy_root=policy_root
    coverage=truth_coverage(primary,evaluation)
    resets=[]
    for e in evaluation:
        if e.get("topic")=="/respawn" and bool(CDR(read_blob(evaluation_root,e["blob"])).scalar("B")):
            resets.append(int(e["dds_source_ns"]) if e.get("dds_source_ns",0)>0 else e.get("callback_entry_wall_ns",e["wall_ns"]))
    sync=Synchronizer(world_id=root.name,config=SyncConfig(max_wait_ns=150_000_000))
    frames=[];epoch=0;applied=0
    # The strict path reads only these three sensor topics. Ground truth is never
    # a Message payload or pose source for this path.
    sensor_topics={"/drone_0/rgb":"rgb","/drone_0/depth":"depth","/drone_0/odom":"odom"}
    last_rgb_ns=-1
    for e in evaluation:
        if e.get("topic")=="/respawn":
            raw=read_blob(evaluation_root,e["blob"])
            if CDR(raw).scalar("B"):
                epoch+=1;sync.reset(epoch,resets[applied]);applied+=1
            continue
        kind=sensor_topics.get(e.get("topic"))
        if not kind:continue
        raw=read_blob(evaluation_root,e["blob"])
        val=odometry(raw) if kind=="odom" else image(raw)
        t=val["stamp_ns"]
        capture_epoch=int(np.searchsorted(resets,t,side="right"))
        payload=Pose(t,val["position"],val["quaternion_xyzw"],val["velocity"],val["pose_covariance"][:3,:3]) if kind=="odom" else SensorImage(val["encoding"],val["pixels"])
        arrival=e.get("callback_entry_wall_ns",e["wall_ns"])
        m=Message(root.name,"drone_0",capture_epoch,e["seq"],kind,t,arrival,payload)
        sync.push(m)
        for f in sync.drain(arrival):
            assert f.epoch==int(np.searchsorted(resets,f.rgb.capture_ns,side="right"))
            assert f.depth.epoch==f.rgb.epoch
            assert abs(f.depth.capture_ns-f.rgb.capture_ns)<=10_000_000
            assert f.bracket_ns[1]-f.bracket_ns[0]<=40_000_000
            assert f.rgb.capture_ns>last_rgb_ns
            last_rgb_ns=f.rgb.capture_ns
            frames.append({"capture_ns":f.rgb.capture_ns,"depth_ns":f.depth.capture_ns,"epoch":f.epoch,
                           "bracket_lo_ns":f.bracket_ns[0],"bracket_hi_ns":f.bracket_ns[1],"ready_ns":f.ready_ns,
                           "skew_ms":(f.depth.capture_ns-f.rgb.capture_ns)/1e6,"pose_span_ms":(f.bracket_ns[1]-f.bracket_ns[0])/1e6})
    pending_before=sum(map(len,sync.images.values()))
    sync.drain(max(e["wall_ns"] for e in evaluation)+1_000_000_000,force=True)
    # Recompute frozen-network outputs from independently reconstructed raw RGB-D.
    policy_entries=[e for e in primary if e["kind"]=="policy"]
    chosen=set(np.linspace(0,max(0,len(policy_entries)-1),min(args.forward_checks,len(policy_entries)),dtype=int))
    import torch
    model,_=load_policy(args.repo,"cuda")
    latest_images=None;ordinal=0;forward_errors={k:0.0 for k in ("endstate","target","cost","score","time")}
    for e in primary:
        if e["kind"]=="callback_begin" and e["method"]=="callback_images":
            latest_images=[read_blob(policy_root,v["blob"]) for v in e["arguments"]]
        if e["kind"]!="policy":continue
        if ordinal in chosen:
            dep,rgb=map(image,latest_images)
            values=preprocess(rgb,dep)
            assert hashlib.sha256(values.tobytes()).hexdigest()==e["input_rgbd"]["sha256"]
            obs=read_array(policy_root,e["input_obs"])
            with torch.inference_mode():pred=model(torch.from_numpy(values).cuda(),torch.from_numpy(obs).cuda())
            for k,v in zip(forward_errors,pred):
                actual=v.cpu().numpy();expected=read_array(policy_root,e["outputs"][k])
                forward_errors[k]=max(forward_errors[k],float(np.max(abs(actual-expected))))
                np.testing.assert_allclose(actual,expected,atol=1e-5,rtol=1e-4)
        ordinal+=1
    with (out/"strict_frames.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(frames[0]));w.writeheader();w.writerows(frames)
    input_events=[e for e in primary if e["kind"]=="input"]
    result={"status":"PASS","truth_coverage":coverage,"strict_pairs":len(frames),"strict_stats":dict(sync.stats),
            "wrong_pair":sum(abs(f["depth_ns"]-f["capture_ns"])>10_000_000 for f in frames),
            "cross_epoch_consumption":sum(f["epoch"]!=int(np.searchsorted(resets,f["capture_ns"],side="right")) or any(int(np.searchsorted(resets,t,side="right"))!=f["epoch"] for t in [f["depth_ns"],f["bracket_lo_ns"],f["bracket_hi_ns"]]) for f in frames),
            "same_exposure_consumed_twice":len(frames)-len({(f["epoch"],f["capture_ns"]) for f in frames}),
            "input_accounting":sync.accounting(),
            "strict_skew_ms":summary([f["skew_ms"] for f in frames]),
            "strict_pose_span_ms":summary([f["pose_span_ms"] for f in frames]),
            "strict_wait_from_header_ms":summary([(f["ready_ns"]-f["capture_ns"])/1e6 for f in frames]),
            "unpaired_at_end_before_explicit_drain":pending_before,"rejections":list(sync.events),
            "forward_recomputed":len(chosen),"forward_max_abs":forward_errors,
            "dds_received_valid":sum(e.get("dds_received_ns",0)>0 for e in input_events),
            "dds_received_total":len(input_events),
            "clock_limit":"header time verified as source-reported; external hardware exposure not asserted",
            "position_source":"robot Odometry only; independent target truth excluded"}
    # Endpoints and denominator are hard gates, rather than dropping unmatched truth.
    if any(not c["first_before_frame"] or not c["last_after_frame"] or c["fraction"]<.99 for c in coverage.values()):
        result["status"]="BLOCKED_TRUTH_COVERAGE"
    missing=set().union(*(set(v["missing_frame_indices"]) for v in coverage.values()))
    result["common_truth"]={"n_frames":next(iter(coverage.values()))["n_frames"],"missing_frame_indices":sorted(missing),"matched":next(iter(coverage.values()))["n_frames"]-len(missing)}
    if any(result[k] for k in ["wrong_pair","cross_epoch_consumption","same_exposure_consumed_twice"]) or not all(v["balanced"] for v in result["input_accounting"].values()):result["status"]="BLOCKED_SYNC_ACCOUNTING"
    write_json(out/"analysis.json",result);print(json.dumps({k:v for k,v in result.items() if k!="rejections"},indent=2))
    return int(result["status"]!="PASS")

if __name__=="__main__":raise SystemExit(main())
