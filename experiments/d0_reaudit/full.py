"""Independently inspect ALL immutable D0 frames, rather than only the review subset."""
import argparse,csv,json,hashlib,time,subprocess
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from experiments.baseline_probe import sha256,write_json
from .cdr import image,odometry
from .math import preprocess,observation,decode
from .ekf import LegacyEKF

def summary(values):
    a = np.asarray(values,dtype=float)
    return {"n":len(a),**({k:float(v) for k,v in zip(("min","median","p95","max"),np.percentile(a,[0,50,95,100]))} if len(a) else {})}

def interpolate(stream, stamp, max_span_ns=40_000_000):
    t,p,v,q = stream
    i = int(np.searchsorted(t,stamp))
    if i<len(t) and t[i]==stamp:
        return {"position":p[i],"velocity":v[i],"quaternion_xyzw":q[i],"span_ns":0}
    if i==0 or i==len(t) or t[i]-t[i-1]>max_span_ns:
        return None
    f=(stamp-t[i-1])/int(t[i]-t[i-1])
    # SLERP via the relative rotation, independent of message callback state.
    r0,r1=Rotation.from_quat(q[i-1]),Rotation.from_quat(q[i])
    r=r0*Rotation.from_rotvec((r0.inv()*r1).as_rotvec()*f)
    return {"position":p[i-1]*(1-f)+p[i]*f,"velocity":v[i-1]*(1-f)+v[i]*f,
            "quaternion_xyzw":r.as_quat(),"span_ns":int(t[i]-t[i-1])}

def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runtime",required=True)
    parser.add_argument("--out",required=True)
    parser.add_argument("--repo",required=True)
    args=parser.parse_args(argv)
    out=Path(args.out);out.mkdir(parents=True,exist_ok=False)
    runtime=Path(args.runtime)
    source_task=json.loads(subprocess.check_output(["git","show",
        "f601f2d4e920e66b6dba0234dd32f481e3d05107:delivery/TASK_STATE.json"],cwd=args.repo,text=True))
    reports,all_rows,reference_pose={},[],{}
    numerical={k:0.0 for k in ("rgbd","observation","all_endstates","all_targets","duration","ekf_before","ekf_after")}
    for name in ("official_take01","official_respawn","official_sweep"):
        root=runtime/name
        expected=source_task["source_event_hashes"][name]
        if sha256(root/"events.jsonl")!=expected:raise ValueError("D0 source hash changed")
        events=[json.loads(s) for s in (root/"events.jsonl").read_text().splitlines()]
        starts={e["frame"]:e for e in events if e["kind"]=="frame_start"}
        done=[e for e in events if e["kind"]=="frame_complete"]
        nms={e["frame"]:e for e in events if e["kind"]=="nms"}
        barriers=np.array([e["wall_ns"] for e in events if e["kind"]=="reset"],dtype=np.int64)
        truth=[json.loads(s) for s in (root/"evaluation.jsonl").read_text().splitlines()]
        target=[e for e in truth if e["kind"]=="target_truth"]
        target_t=np.array([e["stamp"][0]*10**9+e["stamp"][1] for e in target],dtype=np.int64)
        target_p=np.array([e["position"] for e in target]);target_v=np.array([e["velocity"] for e in target])
        poses={};raw_info={};frame_data=[];state=LegacyEKF();previous_epoch=0
        for e in done:
            start=starts[e["frame"]];path=root/e["file"]
            if sha256(path)!=e["sha256"]:raise ValueError(f"corrupt old source {name}/{e['file']}")
            with np.load(path,allow_pickle=False) as a:
                rgb,dep,pose=image(a["ros_rgb"].tobytes()),image(a["ros_depth"].tobytes()),odometry(a["ros_odom"].tobytes())
                tr,td,to=rgb["stamp_ns"],dep["stamp_ns"],pose["stamp_ns"]
                for kind,msg in (("rgb",rgb),("depth",dep)):
                    key=(kind,msg["stamp_ns"])
                    rawhash=hashlib.sha256(a["ros_"+kind].tobytes()).hexdigest()
                    if key in raw_info and raw_info[key][0]!=rawhash:raise ValueError("same timestamp different raw payload")
                    raw_info[key]=(rawhash,e["frame"])
                poses[to]=pose
                if start["epoch"]!=previous_epoch:
                    state=LegacyEKF();previous_epoch=start["epoch"]
                row={"recording":name,"frame":e["frame"],"callback_epoch":start["epoch"],"rgb_ns":tr,"depth_ns":td,"odom_ns":to,
                     "depth_minus_rgb_ms":(td-tr)/1e6,"odom_minus_rgb_ms":(to-tr)/1e6,
                     "rgb_epoch":int(np.searchsorted(barriers,tr,side="right")),"odom_epoch":int(np.searchsorted(barriers,to,side="right")),
                     "has_policy":bool(e["has_policy"]),"accepted":None,
                     "odom_x":float(pose["position"][0]),"odom_y":float(pose["position"][1]),"odom_z":float(pose["position"][2]),
                     "odom_speed":float(np.linalg.norm(pose["velocity"])),"truth_nearest":False,
                     "truth_error_xy_m":None,"distance_xy_m":None,"target_speed":None,"predicted_range_xy_m":None,
                     "bearing_error_deg":None,"phase":"before_reset" if start["epoch"]==0 else "after_reset",
                     "input_rgbd_error":None,"all_grid_error":None}
                if e["has_policy"]:
                    arrays={k:a[k].copy() for k in a.files if not k.startswith("ros_") and k!="input_rgbd"}
                    repacked=preprocess(rgb,dep)
                    er=float(np.max(abs(repacked-a["input_rgbd"])))
                    numerical["rgbd"]=max(numerical["rgbd"],er);row["input_rgbd_error"]=er
                    obs=observation(pose,a["state_before_desire_acc"])
                    numerical["observation"]=max(numerical["observation"],float(np.max(abs(obs-a["input_obs"]))))
                    decoded=decode({k:a["output_"+k] for k in ("endstate","target","cost","score","time")},pose)
                    end_error=float(np.max(abs(decoded["endstate_body"]-a["decoded_endstate"])))
                    target_error=float(np.max(abs(decoded["target_world"]-a["nms_target_world"])))
                    time_error=float(np.max(abs(decoded["duration"]-a["decoded_duration"])))
                    numerical["all_endstates"]=max(numerical["all_endstates"],end_error)
                    numerical["all_targets"]=max(numerical["all_targets"],target_error)
                    numerical["duration"]=max(numerical["duration"],time_error)
                    row["all_grid_error"]=max(end_error,target_error,time_error)
                    numerical["ekf_before"]=max(numerical["ekf_before"],state.compare(a,"ekf_before_"))
                    chosen,accepted=state.step(a["nms_target_world"],a["nms_cost"],a["nms_score"])
                    numerical["ekf_after"]=max(numerical["ekf_after"],state.compare(a,"ekf_after_"))
                    if (chosen,accepted)!=(nms[e["frame"]]["action_id"],nms[e["frame"]]["have_target"]):raise ValueError("independent NMS differs")
                    row["accepted"]=accepted
                    if len(target_t):
                        i=int(np.argmin(abs(target_t-tr)))
                        matching=abs(int(target_t[i])-tr)<=50_000_000 and np.all(abs(barriers-tr)>=100_000_000)
                        row["truth_nearest"]=bool(matching)
                        if matching:
                            row["target_speed"]=float(np.linalg.norm(target_v[i,:2]))
                        if accepted and matching:
                            pred=a["decoded_target"]
                            row["truth_error_xy_m"]=float(np.linalg.norm(pred[:2]-target_p[i,:2]))
                            actual=target_p[i,:2]-pose["position"][:2]
                            est=pred[:2]-pose["position"][:2]
                            row["distance_xy_m"]=float(np.linalg.norm(actual))
                            row["predicted_range_xy_m"]=float(np.linalg.norm(est))
                            if np.linalg.norm(actual)*np.linalg.norm(est)>1e-9:
                                row["bearing_error_deg"]=float(np.degrees(np.arccos(np.clip(np.dot(actual,est)/(np.linalg.norm(actual)*np.linalg.norm(est)),-1,1))))
                    row["inferred_legacy_lost_time"]=state.lost_time if np.isfinite(state.lost_time) else None
                    row["legacy_lost_time_initialized"]=bool(np.isfinite(state.lost_time))
                frame_data.append(row)
        # Build a capture-time pose stream from ALL saved odometry plus the independent evaluator.
        for e in truth:
            if e["kind"]=="drone_truth":
                ns=e["stamp"][0]*10**9+e["stamp"][1]
                if ns not in poses:
                    # Evaluation omitted orientation: position-only interpolation is reported separately.
                    pass
        t=np.array(sorted(poses),dtype=np.int64)
        pp=np.array([poses[x]["position"] for x in t]);vv=np.array([poses[x]["velocity"] for x in t]);qq=np.array([poses[x]["quaternion_xyzw"] for x in t])
        stream=(t,pp,vv,qq)
        for row in frame_data:
            tr=row["rgb_ns"]
            aligned=interpolate(stream,tr)
            # Never interpolate across a reset or a physical position jump.
            i=int(np.searchsorted(t,tr))
            if 0<i<len(t) and ((np.searchsorted(barriers,t[i-1],side="right")!=np.searchsorted(barriers,t[i],side="right")) or np.linalg.norm(pp[i]-pp[i-1])>1.5):
                aligned=None
            row["pose_bracketed"]=aligned is not None
            row["pose_span_ms"]=aligned["span_ns"]/1e6 if aligned is not None else None
            row["exact_depth_available"] = ("depth",tr) in raw_info
            row["mixed_reset"] = row["rgb_epoch"]!=row["odom_epoch"]
            row["abnormal_opening"] = row["callback_epoch"]==0 and (row["odom_z"]<.5 or abs(row["odom_x"]-45)>50 or abs(row["odom_y"]+50)>50 or row["odom_speed"]>7)
            if row["abnormal_opening"]:row["phase"]="abnormal_opening"
            elif np.any(abs(barriers-tr)<200_000_000):row["phase"]="reset_transition"
            if aligned is not None:
                row["pose_correction_m"]=float(np.linalg.norm(aligned["position"]-np.array([row["odom_x"],row["odom_y"],row["odom_z"]])))
            else:row["pose_correction_m"]=None
        valid=[r for r in frame_data if r["has_policy"]]
        evaluated=[r for r in valid if r["truth_error_xy_m"] is not None]
        bins={}
        for lo,hi in ((0,5),(5,10),(10,15),(15,20),(20,25),(25,10000)):
            selected=[r for r in evaluated if lo<r["distance_xy_m"]<=hi]
            bins[f"({lo},{hi}]"]={"error_xy_m":summary([r["truth_error_xy_m"] for r in selected]),
                                  "bearing_error_deg":summary([r["bearing_error_deg"] for r in selected if r["bearing_error_deg"] is not None]),
                                  "over_1m":sum(r["truth_error_xy_m"]>1 for r in selected)}
        reports[name]={"callbacks":len(done),"policy_frames":len(valid),"accepted":sum(r["accepted"] for r in valid),
                       "abnormal_opening":sum(r["abnormal_opening"] for r in valid),
                       "mixed_reset_frames":[r["frame"] for r in valid if r["mixed_reset"]],
                       "rgb_depth_skewed":sum(r["depth_ns"]!=r["rgb_ns"] for r in valid),
                       "exact_depth_repairable":sum(r["depth_ns"]!=r["rgb_ns"] and r["exact_depth_available"] for r in valid),
                       "pose_age_ms":summary([r["odom_minus_rgb_ms"] for r in valid]),
                       "pose_bracketed":sum(r["pose_bracketed"] for r in valid),
                       "truth_matchable":sum(r["truth_nearest"] for r in valid),"evaluated_accepted":len(evaluated),
                       "accepted_without_truth":sum(r["accepted"] and not r["truth_nearest"] for r in valid),
                       "distance_bins":bins}
        all_rows.extend(frame_data)
    with (out/"all_frames.csv").open("w",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(all_rows[0]));writer.writeheader();writer.writerows(all_rows)
    result={"basis":"independent raw-CDR/matrix/estimator reconstruction of all original NPZ; no reviewer CSV used",
            "all_callbacks":len(all_rows),"policy_frames":sum(r["has_policy"] for r in all_rows),
            "numerical_maxima":numerical,"sessions":reports,
            "inference_boundary":"old lost_time can be reconstructed from complete E0 sequence but was not recorded; callback order/yaw cannot be recovered from old data"}
    write_json(out/"summary.json",result)
    if numerical["rgbd"]>0 or any(numerical[k]>1e-5 for k in numerical if k!="rgbd"):
        raise ValueError("independent numerical mismatch")
    print(json.dumps(result,indent=2))

if __name__=="__main__":raise SystemExit(main())
