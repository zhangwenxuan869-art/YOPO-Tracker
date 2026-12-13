"""Export improved D0 review indices and contiguous windows without changing sources."""
import argparse,json,csv
from pathlib import Path
from experiments.baseline_probe import write_json,sha256
from .sampling import stratified_indices,continuous_windows

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("--old-runtime",required=True);p.add_argument("--audit",required=True);p.add_argument("--out",required=True)
    a=p.parse_args(argv);out=Path(a.out);out.mkdir(parents=True,exist_ok=False)
    rows=list(csv.DictReader((Path(a.audit)/"all_frames.csv").open()))
    groups=[];samples=[];windows=[]
    for name,quota in (("official_take01",34),("official_respawn",33),("official_sweep",33)):
        root=Path(a.old_runtime)/name
        ev=[json.loads(s) for s in (root/"events.jsonl").read_text().splitlines()]
        starts={e["frame"]:e for e in ev if e["kind"]=="frame_start"}
        done={e["frame"]:e for e in ev if e["kind"]=="frame_complete" and e["has_policy"]}
        rr={int(r["frame"]):r for r in rows if r["recording"]==name}
        normal=[i for i in done if rr[i]["abnormal_opening"]!="True"]
        abnormal=[i for i in done if rr[i]["abnormal_opening"]=="True"]
        # Invalid opening examples are explicitly retained for audit, never silently
        # sampled as normal no-target training or baseline frames.
        audit_negative=[abnormal[0],abnormal[len(abnormal)//2],abnormal[-1]] if abnormal else []
        eligible=sorted(set(normal+audit_negative))
        reset=next(e for e in ev if e["kind"]=="reset")
        reset_frame=next(i for i,s in starts.items() if s["seq"]>reset["seq"])
        required=set(audit_negative+[eligible[-1]])
        for n in [reset_frame-2,reset_frame-1,reset_frame,reset_frame+1,reset_frame+4,reset_frame+8]:
            if n in eligible:required.add(n)
        events=[("reset",reset_frame)]
        if name=="official_sweep":
            for n in [195,200,203,214,226,227,228,235,392,470]:
                if n in eligible:required.add(n)
            events += [("occlusion_recovery",214),("rgb_depth_skew",430)]
        if name=="official_take01":
            actions=[json.loads(s) for s in (root/"evaluation.jsonl").read_text().splitlines()]
            for act in actions:
                if act.get("kind")=="script" and act.get("action")!="reset":
                    center=min(starts,key=lambda i:abs(starts[i]["wall_ns"]-act["wall_ns"]))
                    if center in eligible:required.add(center)
                    events.append((act["action"],center))
            for n in [465,470,500,529]:
                if n in eligible:required.add(n)
        times=[starts[i]["rgb_stamp"]["sec"]*10**9+starts[i]["rgb_stamp"]["nanosec"] for i in eligible]
        ids=stratified_indices(times,quota,[eligible.index(i) for i in sorted(required)])
        selected=[eligible[i] for i in ids]
        intervals=continuous_windows(sorted(starts),events,20,45)
        for w in intervals:
            w["recording"]=name;w["source_events_sha256"]=sha256(root/"events.jsonl")
            w["semantics"]="continuous original input frames; old callback/clock state is incomplete, not a whole-command replay proof"
            windows.append(w)
        for i in selected:
            e=done[i];samples.append({"recording":name,"frame":i,"phase":rr[i]["phase"],"accepted":rr[i]["accepted"],
                          "truth_covered":rr[i]["truth_nearest"],"source_file":e["file"],"bytes":e["bytes"],"sha256":e["sha256"]})
        groups.append({"recording":name,"quota":quota,"eligible":len(eligible),"abnormal_audit_only":audit_negative,
                       "selected_frames":selected,"last_source_frame":max(done),"tail_selected":max(selected)==max(done),
                       "normal_pool_excludes_abnormal_opening":True})
    assert len(samples)==100 and len({(s["recording"],s["frame"]) for s in samples})==100
    write_json(out/"review_indices.json",{"schema":2,"samples":samples,"groups":groups,
               "sampling_use":"audit coverage only; all error statistics use the full available data, not these samples"})
    write_json(out/"continuous_windows.json",{"windows":windows,"overwrite_old_records":False})
    print(json.dumps(groups,indent=2))
    return 0
if __name__=="__main__":raise SystemExit(main())
