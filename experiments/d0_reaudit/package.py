"""Build auditable D1 packages without rewriting the original D0 sessions."""
import argparse,io,json,tarfile,hashlib
from pathlib import Path
import numpy as np
from experiments.baseline_probe import sha256,write_json
from experiments.d0_reaudit.trace import read_blob
from experiments.d0_reaudit.math import preprocess
from experiments.d0_reaudit.cdr import image

def add_bytes(tar,name,data):
    info=tarfile.TarInfo(name);info.size=len(data);info.mtime=0;info.mode=0o644
    tar.addfile(info,io.BytesIO(data))

def pack_legacy(old_runtime,selection,out):
    sample=json.loads((selection/"review_indices.json").read_text())
    windows=json.loads((selection/"continuous_windows.json").read_text())["windows"]
    manifests=[];contact=[]
    for group in sample["groups"]:
        name=group["recording"];root=old_runtime/name
        events=[json.loads(s) for s in (root/"events.jsonl").read_text().splitlines()]
        complete={e["frame"]:e for e in events if e["kind"]=="frame_complete"}
        chosen=set(group["selected_frames"]);continuous={i for w in windows if w["recording"]==name for i in w["frames"]}
        archive=out/(name+"_review_continuous.tar.xz")
        if archive.exists():raise FileExistsError(archive)
        entries=[]
        with tarfile.open(archive,"w:xz",preset=6) as tar:
            readme={"schema":2,"role":"legacy D0 exact audit samples plus losslessly reconstructable continuous sensor windows",
                    "source_events_sha256":sha256(root/"events.jsonl"),"exact_original_samples":sorted(chosen),
                    "continuous_windows":[w for w in windows if w["recording"]==name],
                    "limitations":"old callback ordering/intra-method clocks were not fully recorded; these sensor windows do not establish whole-command replay"}
            add_bytes(tar,"README.json",(json.dumps(readme,indent=2)+"\n").encode())
            for i in sorted(chosen|continuous):
                source=root/complete[i]["file"]
                if sha256(source)!=complete[i]["sha256"]:raise ValueError("source changed")
                if i in chosen:
                    data=source.read_bytes();member="exact_samples/"+source.name;kind="exact_original_npz"
                    with np.load(source,allow_pickle=False) as a:
                        rgb=image(a["ros_rgb"].tobytes());contact.append((name,i,rgb["pixels"].copy(),rgb["encoding"]))
                else:
                    with np.load(source,allow_pickle=False) as a:
                        arrays={k:a[k] for k in a.files if k!="input_rgbd"}
                        expected=hashlib.sha256(a["input_rgbd"].tobytes()).hexdigest() if "input_rgbd" in a else None
                        if expected:
                            rebuilt=preprocess(image(a["ros_rgb"].tobytes()),image(a["ros_depth"].tobytes()))
                            if hashlib.sha256(rebuilt.tobytes()).hexdigest()!=expected:raise ValueError("preprocess cannot reconstruct exact tensor")
                            arrays["input_rgbd_sha256_utf8"]=np.frombuffer(expected.encode(),dtype=np.uint8)
                        buffer=io.BytesIO();np.savez(buffer,**arrays);data=buffer.getvalue()
                    member="continuous/"+source.name;kind="lossless_tensor_content_compact"
                add_bytes(tar,member,data)
                entries.append({"member":member,"kind":kind,"frame":i,"original_sha256":complete[i]["sha256"],
                                "bytes":len(data),"sha256":hashlib.sha256(data).hexdigest()})
            for filename in ("events.jsonl","evaluation.jsonl"):
                data=(root/filename).read_bytes();add_bytes(tar,filename,data)
                entries.append({"member":filename,"bytes":len(data),"sha256":hashlib.sha256(data).hexdigest()})
            add_bytes(tar,"manifest.json",(json.dumps({"files":entries},indent=2)+"\n").encode())
        manifests.append({"archive":archive.name,"bytes":archive.stat().st_size,"sha256":sha256(archive),
                          "exact_samples":len(chosen),"continuous_original_frames":len(continuous)})
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(10,10,figsize=(20,12),layout="constrained")
    for ax,(name,i,pixels,encoding) in zip(axes.flat,contact):
        if encoding=="bgr8":pixels=pixels[...,::-1]
        ax.imshow(pixels);ax.set_title(name.replace("official_","")+" "+str(i),fontsize=6);ax.axis("off")
    fig.savefig(out/"all_100_review_contact.png",dpi=150);plt.close(fig)
    write_json(out/"legacy_packages.json",{"packages":manifests,"samples":len(contact)})
    return manifests

def pack_callback_session(session,out):
    """Full original policy trace plus compact complete evaluation/actuation streams."""
    destination=out/"complete_callback_replay.tar.xz"
    if destination.exists():raise FileExistsError(destination)
    primary=session/"policy";ev=session/"evaluation"
    eval_rows=[json.loads(s) for s in (ev/"events.jsonl").read_text().splitlines()]
    excluded={"/drone_0/rgb","/drone_0/depth"} # already present in the primary ingress stream
    chosen=[e for e in eval_rows if e.get("topic") not in excluded]
    binary=io.BytesIO();dedup={}
    for row in chosen:
        if "blob" not in row:continue
        blob=row["blob"];digest=blob["sha256"]
        if digest not in dedup:
            data=read_blob(ev,blob);offset=binary.tell();binary.write(data)
            dedup[digest]={"offset":offset,"bytes":len(data),"sha256":digest}
        row["blob"]=dedup[digest]
    # This is explicitly a compact evaluation view; policy events/data stay exact.
    raw_eval=binary.getvalue()
    end=chosen[-1]
    if end["kind"]!="session_end":raise ValueError("evaluation incomplete")
    end["data_bytes"]=len(raw_eval);end["data_sha256"]=hashlib.sha256(raw_eval).hexdigest()
    for i,row in enumerate(chosen):row["original_seq"]=row["seq"];row["seq"]=i
    entries=[]
    with tarfile.open(destination,"w:xz",preset=6) as tar:
        files=[("policy/events.jsonl",(primary/"events.jsonl").read_bytes()),
               ("policy/messages.bin",(primary/"messages.bin").read_bytes()),
               ("evaluation/events.jsonl",("".join(json.dumps(e,separators=(",",":"))+"\n" for e in chosen)).encode()),
               ("evaluation/messages.bin",raw_eval),
               ("session_config.json",(session/"session_config.json").read_bytes()),
               ("replay_reference.json",(session/"replay.json").read_bytes())]
        for name,data in files:
            add_bytes(tar,name,data);entries.append({"member":name,"bytes":len(data),"sha256":hashlib.sha256(data).hexdigest()})
        add_bytes(tar,"manifest.json",(json.dumps({"schema":2,"policy_trace_exact":True,
                  "evaluation_view":"raw RGB/depth omitted as duplicate; all truth, odometry, TF and actuation retained",
                  "files":entries},indent=2)+"\n").encode())
    result={"archive":destination.name,"bytes":destination.stat().st_size,"sha256":sha256(destination)}
    write_json(out/"callback_package.json",result);return result

def verify_archive(path):
    hashes={};manifest=None;raw_bytes=0;files=0
    with tarfile.open(path,"r|xz") as tar:
        for member in tar:
            if not member.isfile() or Path(member.name).is_absolute() or ".." in Path(member.name).parts:
                raise ValueError("unsafe member")
            if member.name in hashes:raise ValueError("duplicate member")
            data=tar.extractfile(member).read();raw_bytes+=len(data);files+=1
            hashes[member.name]=(len(data),hashlib.sha256(data).hexdigest())
            if member.name=="manifest.json":manifest=json.loads(data)
    if manifest is None:raise ValueError("missing manifest")
    for entry in manifest["files"]:
        if hashes.get(entry["member"])!=(entry["bytes"],entry["sha256"]):raise ValueError("member hash mismatch")
    return {"path":str(path),"members":files,"uncompressed_bytes":raw_bytes,"sha256":sha256(path),"status":"PASS"}

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("--runtime",required=True);p.add_argument("--old-runtime",required=True);p.add_argument("--out",required=True)
    a=p.parse_args(argv);out=Path(a.out);out.mkdir(parents=True,exist_ok=False);runtime=Path(a.runtime)
    pack_legacy(Path(a.old_runtime),runtime/"review_selection_v2",out)
    pack_callback_session(runtime/"clean_frame_clock_06",out)
    reports=[verify_archive(f) for f in sorted(out.glob("*.tar.xz"))]
    write_json(out/"package_verification.json",{"archives":reports});print(json.dumps(reports,indent=2))
    return 0
if __name__=="__main__":raise SystemExit(main())
