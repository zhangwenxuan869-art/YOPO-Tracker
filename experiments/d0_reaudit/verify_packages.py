"""Independently verify archive members, reconstructed tensors and extracted GT coverage."""
import argparse,io,json,tarfile,hashlib
from pathlib import Path
import numpy as np
from .package import verify_archive
from .math import preprocess
from .cdr import image
from .analyze_trace import stream,truth_coverage
from experiments.baseline_probe import write_json

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--packages",required=True);p.add_argument("--extracted-trace",required=True);p.add_argument("--out",required=True)
    a=p.parse_args(argv);reports=[];checked=exact=no_policy=0
    for path in sorted(Path(a.packages).glob("*.tar.xz")):
        reports.append(verify_archive(path))
        if path.name=="complete_callback_replay.tar.xz":continue
        with tarfile.open(path,"r|xz") as t:
            for member in t:
                if member.name.startswith("exact_samples/"):exact+=1
                if not member.name.startswith("continuous/"):continue
                with np.load(io.BytesIO(t.extractfile(member).read()),allow_pickle=False) as data:
                    if "input_rgbd_sha256_utf8" not in data:
                        if any(k.startswith("output_") for k in data.files):raise ValueError("policy tensor hash missing")
                        no_policy+=1;continue
                    expected=data["input_rgbd_sha256_utf8"].tobytes().decode()
                    raw=preprocess(image(data["ros_rgb"].tobytes()),image(data["ros_depth"].tobytes()))
                    if hashlib.sha256(raw.tobytes()).hexdigest()!=expected:raise ValueError("tensor reconstruction differs")
                    checked+=1
    root=Path(a.extracted_trace);truth_coverage.policy_root=root/"policy"
    coverage=truth_coverage(stream(root/"policy"),stream(root/"evaluation"))
    if exact!=100 or not all(v["fraction"]==1 for v in coverage.values()):raise ValueError("sample/coverage gate")
    report={"status":"PASS","archives":reports,"exact_original_samples":exact,
        "continuous_tensors_reconstructed_exact":checked,"continuous_no_policy_frames":no_policy,
        "extracted_truth_coverage":coverage}
    write_json(a.out,report);print(json.dumps(report,indent=2));return 0
if __name__=="__main__":raise SystemExit(main())
