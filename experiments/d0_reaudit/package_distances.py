"""Package all seven distance/clock probes; keep raw policy inputs and complete GT."""
import argparse,io,json,hashlib,tarfile
from pathlib import Path
from .trace import read_blob
from .package import add_bytes,verify_archive
from experiments.baseline_probe import write_json

def compact_evaluation(root):
    rows=[json.loads(s) for s in (root/"events.jsonl").read_text().splitlines()]
    chosen=rows
    for e in chosen:
        if e.get("topic") in {"/drone_0/rgb","/drone_0/depth"}:
            e.pop("blob",None);e["omitted_image_payload"]=True
    b=io.BytesIO();refs={}
    for e in chosen:
        if "blob" not in e:continue
        digest=e["blob"]["sha256"]
        if digest not in refs:
            raw=read_blob(root,e["blob"]);offset=b.tell();b.write(raw)
            refs[digest]={"offset":offset,"bytes":len(raw),"sha256":digest}
        e["blob"]=refs[digest]
    raw=b.getvalue()
    assert chosen[-1]["kind"]=="session_end"
    chosen[-1]["data_bytes"]=len(raw);chosen[-1]["data_sha256"]=hashlib.sha256(raw).hexdigest()
    for i,e in enumerate(chosen):e["original_seq"]=e["seq"];e["seq"]=i
    return ("".join(json.dumps(e,separators=(",",":"))+"\n" for e in chosen)).encode(),raw

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--runtime",required=True);p.add_argument("--out",required=True)
    a=p.parse_args(argv);runtime=Path(a.runtime);out=Path(a.out);out.mkdir(parents=True,exist_ok=False)
    groups=[("02_05",["distance_02m","distance_05m"]),("10_15",["distance_10m","distance_15m"]),
        ("20_25_clock",["distance_20m","distance_25m","frame_clock_05m"])]
    reports=[]
    for tag,names in groups:
        path=out/("distance_"+tag+".tar.xz");entries=[]
        with tarfile.open(path,"w:xz",preset=3) as tar:
            files=[("label_reference_calibration.json",(runtime/"label_reference_calibration.json").read_bytes())]
            for name in names:
                root=runtime/name
                for fn in ["events.jsonl","messages.bin"]:files.append((name+"/policy/"+fn,(root/"policy"/fn).read_bytes()))
                ev,raw=compact_evaluation(root/"evaluation")
                files.extend([(name+"/evaluation/events.jsonl",ev),(name+"/evaluation/messages.bin",raw)])
                for fn in ["session_config.json","accepted_start.json"]:files.append((name+"/"+fn,(root/fn).read_bytes()))
            for member,data in files:
                add_bytes(tar,member,data);entries.append({"member":member,"bytes":len(data),"sha256":hashlib.sha256(data).hexdigest()})
            add_bytes(tar,"manifest.json",(json.dumps({"files":entries,"policy_trace_exact":True,
                "evaluation_view":"evaluation image payloads omitted; all image clock metadata, GT/odometry/actuation retained"},indent=2)+"\n").encode())
        reports.append(verify_archive(path))
    write_json(out/"distance_package_verification.json",{"archives":reports})
    print(json.dumps(reports,indent=2));return 0
if __name__=="__main__":raise SystemExit(main())
