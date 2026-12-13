"""Distance-conditioned errors, coverage and sender-clock ablations from raw data."""
import argparse,json,csv
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from .trace import read_blob,read_array
from .cdr import odometry,image
from .full import summary
from .analyze_trace import stream
from experiments.baseline_probe import write_json

def interp(t,p,stamp,max_gap):
    i=int(np.searchsorted(t,stamp))
    if i<len(t) and t[i]==stamp:return p[i]
    if i==0 or i==len(t) or t[i]-t[i-1]>max_gap:return None
    f=(stamp-t[i-1])/int(t[i]-t[i-1]);return p[i-1]*(1-f)+p[i]*f

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("--runtime",required=True);p.add_argument("--out",required=True)
    args=p.parse_args(argv);runtime=Path(args.runtime);out=Path(args.out);out.mkdir(parents=True,exist_ok=False)
    reference=json.loads((runtime/"label_reference_calibration.json").read_text())
    heights=[v["serialized_target_label_height_m"] for v in reference["components"]]
    if max(heights)-min(heights)>1e-6:raise ValueError("reference points differ")
    height=heights[0]
    all_rows=[];groups={};clock_stats={}
    sessions=[f"distance_{d:02d}m" for d in (2,5,10,15,20,25)]+["frame_clock_05m"]
    for name in sessions:
        root=runtime/name;primary=stream(root/"policy");evaluation=stream(root/"evaluation")
        truth=[e for e in evaluation if e.get("topic")=="/character_0/odom"]
        own=[e for e in evaluation if e.get("topic")=="/drone_0/odom"]
        gt=[odometry(read_blob(root/"evaluation",e["blob"])) for e in truth]
        ego=[odometry(read_blob(root/"evaluation",e["blob"])) for e in own]
        tt=np.array([v["stamp_ns"] for v in gt],dtype=np.int64);tp=np.array([v["position"] for v in gt])
        et=np.array([v["stamp_ns"] for v in ego],dtype=np.int64);ep=np.array([v["position"] for v in ego])
        frames=[e for e in primary if e["kind"]=="diagnostic_frame"];rows=[]
        for e in frames:
            stamp=e["capture_ns"];target_origin=interp(tt,tp,stamp,150_000_000);truth_ego=interp(et,ep,stamp,40_000_000)
            ref=target_origin+np.array([0,0,height]) if target_origin is not None else None
            pose={k:read_array(root/"policy",v) for k,v in e["pose"].items()}
            values={k:read_array(root/"policy",v) for k,v in e["outputs"].items()}
            idx=e["raw_id"];pred=np.array(e["raw_target"]) if idx is not None else None
            row={"session":name,"frame":e["frame"],"capture_ns":stamp,"depth_ns":e["depth_ns"],
                 "raw_accepted":e["raw_accepted"],"legacy_accepted":e["legacy_accepted"],"truth_covered":ref is not None and truth_ego is not None,
                 "distance_xy_m":float(np.linalg.norm(target_origin[:2]-truth_ego[:2])) if ref is not None and truth_ego is not None else None,
                 "error_xy_m":float(np.linalg.norm(pred[:2]-ref[:2])) if pred is not None and ref is not None else None,
                 "error_3d_reference_m":float(np.linalg.norm(pred-ref)) if pred is not None and ref is not None else None,
                 "axis_depth_error_m":None,"bearing_error_deg":None,"score":e["max_score"],
                 "raw_body_speed_mps":float(np.linalg.norm(pose["velocity"]))}
            if pred is not None and ref is not None:
                true=ref-pose["position"];est=pred-pose["position"]
                R=Rotation.from_quat(pose["quaternion_xyzw"]).as_matrix()
                row["axis_depth_error_m"]=float(values["target"].reshape(3,15)[2,idx]-(R.T@true)[0])
                if np.linalg.norm(true)*np.linalg.norm(est)>0:
                    row["bearing_error_deg"]=float(np.degrees(np.arccos(np.clip(np.dot(true,est)/(np.linalg.norm(true)*np.linalg.norm(est)),-1,1))))
            rows.append(row)
        # These are fixed-pose shadow observations, not independent trials or tracking success.
        groups[name]={"frames":len(rows),"truth_covered":sum(r["truth_covered"] for r in rows),
                      "raw_accepted":sum(r["raw_accepted"] for r in rows),"legacy_accepted":sum(r["legacy_accepted"] for r in rows),
                      "actual_distance_m":summary([r["distance_xy_m"] for r in rows if r["distance_xy_m"] is not None]),
                      "xy_error_m":summary([r["error_xy_m"] for r in rows if r["error_xy_m"] is not None]),
                      "reference_3d_error_m":summary([r["error_3d_reference_m"] for r in rows if r["error_3d_reference_m"] is not None]),
                      "axis_depth_error_m":summary([r["axis_depth_error_m"] for r in rows if r["axis_depth_error_m"] is not None]),
                      "bearing_error_deg":summary([r["bearing_error_deg"] for r in rows if r["bearing_error_deg"] is not None]),
                      "body_speed_mps":summary([r["raw_body_speed_mps"] for r in rows]),
                      "control_commands_published":sum(e.get("topic")=="/so3_control/pos_cmd" for e in evaluation),
                      "visibility":"not segmentation-labelled; fixed forest can occlude the target",
                      "replicates":1,"intervals":"descriptive frame quantiles only; no IID confidence intervals"}
        clock_stats[name]={}
        for topic in ("/drone_0/rgb","/drone_0/depth","/character_0/odom"):
            v=[e for e in evaluation if e.get("topic")==topic and e.get("sender_header_ns")]
            clock_stats[name][topic]=summary([(e["dds_source_ns"]-e["sender_header_ns"])/1e6 for e in v])
        all_rows+=rows
        if groups[name]["control_commands_published"]!=0:raise ValueError("shadow condition contaminated by control")
        if not all(r["truth_covered"] for r in rows):raise ValueError("controlled-distance truth incomplete")
    with (out/"distance_frames.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(all_rows[0]));w.writeheader();w.writerows(all_rows)
    result={"reference_height_m":height,"reference_source":"actual serialized offline/online release components, not fitted residual",
            "groups":groups,"clock_delta_to_dds_publish_ms":clock_stats,
            "scope":"same unmodified network/weights, static original-controller hover; environment/view occlusion still confounded, not universal range limits"}
    write_json(out/"distance_summary.json",result)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(1,3,figsize=(12,3.5),layout="constrained")
    names=sessions[:6];x=np.array([2,5,10,15,20,25])
    med=[groups[n]["xy_error_m"].get("median",np.nan) for n in names]
    p95=[groups[n]["xy_error_m"].get("p95",np.nan) for n in names]
    axes[0].plot(x,med,"o-",label="median");axes[0].plot(x,p95,"s--",label="P95")
    axes[0].set_ylabel("Accepted raw XY error (m)");axes[0].legend();axes[0].set_xlabel("Nominal range (m)")
    axes[1].plot(x,[groups[n]["raw_accepted"]/groups[n]["frames"] for n in names],"o-",label="score > 0.9")
    axes[1].plot(x,[groups[n]["legacy_accepted"]/groups[n]["frames"] for n in names],"s--",label="legacy confirmed")
    axes[1].set_ylim(-.05,1.05);axes[1].set_ylabel("Fraction of recorded frames");axes[1].set_xlabel("Nominal range (m)");axes[1].legend()
    before=clock_stats["distance_05m"]["/drone_0/rgb"]
    after=clock_stats["frame_clock_05m"]["/drone_0/rgb"]
    axes[2].bar([0,1],[before["median"],after["median"]]);axes[2].set_xticks([0,1],["frozen clock","per-frame map"])
    axes[2].set_ylabel("Header to DDS publication median (ms)")
    fig.savefig(out/"distance_and_clock.png",dpi=160);plt.close(fig)
    # Visual evidence uses unmodified raw RGB, sampled per condition.
    fig,axes=plt.subplots(2,3,figsize=(12,5),layout="constrained")
    for ax,name in zip(axes.flat,names):
        root=runtime/name;events=stream(root/"policy");f=next(e for e in events if e["kind"]=="diagnostic_frame")
        im=image(read_blob(root/"policy",f["rgb_blob"]));pixels=im["pixels"]
        if im["encoding"]=="bgr8":pixels=pixels[...,::-1]
        ax.imshow(pixels);ax.set_title(name+"; score="+str(round(f["max_score"],3)));ax.axis("off")
    fig.savefig(out/"distance_rgb.png",dpi=160);plt.close(fig)
    print(json.dumps({k:{"frames":v["frames"],"accepted":v["raw_accepted"],"xy":v["xy_error_m"]} for k,v in groups.items()},indent=2))
    return 0

if __name__=="__main__":raise SystemExit(main())
