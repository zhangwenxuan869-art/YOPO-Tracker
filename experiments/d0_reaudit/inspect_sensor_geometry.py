"""Inspect published sensor calibration and TF from the delivered raw trace."""
import argparse,json,hashlib
from pathlib import Path
import numpy as np
from .trace import read_blob
from .cdr import image
from experiments.baseline_probe import write_json

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("--session",required=True);p.add_argument("--out",required=True)
    a=p.parse_args(argv);root=Path(a.session)
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    cameras=[];transforms=[];seen=set()
    for row in (json.loads(s) for s in (root/"evaluation/events.jsonl").read_text().splitlines()):
        if row.get("topic") not in {"/drone_0/camera_info","/tf_static"}:continue
        raw=read_blob(root/"evaluation",row["blob"]);msg=deserialize_message(raw,get_message(row["ros_type"]))
        if row["topic"].endswith("camera_info"):
            key=tuple(msg.k)
            if key in seen:continue
            seen.add(key);k=np.array(msg.k).reshape(3,3)
            cameras.append({"width":msg.width,"height":msg.height,"frame_id":msg.header.frame_id,"K":k.tolist(),
                "D":list(msg.d),"distortion_model":msg.distortion_model,
                "scaled_K_320x192":(np.diag([320/msg.width,192/msg.height,1])@k).tolist(),
                "raw_cdr_sha256":hashlib.sha256(raw).hexdigest()})
        else:
            for t in msg.transforms:
                key=(t.header.frame_id,t.child_frame_id)
                if key in seen:continue
                seen.add(key);v=t.transform
                transforms.append({"parent":key[0],"child":key[1],"translation":[v.translation.x,v.translation.y,v.translation.z],
                    "rotation_xyzw":[v.rotation.x,v.rotation.y,v.rotation.z,v.rotation.w],
                    "raw_cdr_sha256":hashlib.sha256(raw).hexdigest()})
    primary=[json.loads(s) for s in (root/"policy/events.jsonl").read_text().splitlines()]
    first=next(e for e in primary if e["kind"]=="callback_begin" and e["method"]=="callback_images")
    images=[]
    for arg in first["arguments"]:
        val=image(read_blob(root/"policy",arg["blob"]))
        images.append({"encoding":val["encoding"],"shape":list(val["pixels"].shape),"dtype":str(val["pixels"].dtype)})
    if len(cameras)!=1 or cameras[0]["width"]!=480 or cameras[0]["height"]!=270:raise ValueError("unexpected camera declaration")
    expected=270/2/np.tan(np.pi/6)
    assert abs(cameras[0]["K"][0][0]-expected)<1e-4
    assert any(t["child"]=="camera_frame" and np.allclose(t["translation"],[0,0,.1]) for t in transforms)
    report={"status":"PASS","published_camera_info":cameras,"published_static_tf":transforms,"actual_raw_images":images,
        "depth_units":"16UC1 millimeters converted once to meters by frozen preprocessing",
        "limit":"published calibration verified, not an independent physical camera/exposure metrology",
        "network_geometry":"original K=160 cx160 cy96 and zero translation retained as separate equivalent model",
        "pixel_convention":"published K cx240 cy135; Bullet index-center convention cx239.5 cy134.5"}
    write_json(a.out,report);print(json.dumps(report,indent=2));return 0
if __name__=="__main__":raise SystemExit(main())
