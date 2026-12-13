"""Pinned-release metadata reference point extraction. No residual fitting."""
import argparse,json,struct,sys,hashlib
from pathlib import Path
from experiments.baseline_probe import write_json

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--data",required=True);p.add_argument("--metadata-python",required=True);p.add_argument("--out",required=True)
    args=p.parse_args(argv)
    sys.path.append(args.metadata_python)
    import UnityPy
    root=Path(args.data)
    env=UnityPy.load(*(str(root/name) for name in ("level0","globalgamemanagers.assets","resources.assets")))
    result={"basis":"serialized release components plus matching BuildCsvRow IL and unchanged training loader",
            "semantics":"character Transform.position + world up * targetLabelHeight; ROS world up is +Z",
            "fitted_from_errors":False,"components":[],"cameras":[]}
    go_names={}
    for o in env.objects:
        if o.type.name=="GameObject":
            t=o.read_typetree(check_read=False);go_names[(o.assets_file.name,o.path_id)]=t.get("m_Name")
    for obj in env.objects:
        if obj.type.name=="MonoBehaviour" and obj.assets_file.name=="level0" and obj.path_id in (791,793):
            raw=obj.get_raw_data();cursor=28
            def scalar(fmt):
                nonlocal cursor
                size=struct.calcsize("<"+fmt)
                if cursor+size>len(raw):raise ValueError("component truncated")
                v=struct.unpack_from("<"+fmt,raw,cursor);cursor+=size
                return v[0] if len(v)==1 else v
            def string():
                nonlocal cursor
                n=scalar("i")
                if not 0<=n<1024:raise ValueError("component string schema mismatch")
                v=raw[cursor:cursor+n].decode();cursor=(cursor+n+3)&~3
                return v
            name=string();refs=[scalar("iq") for _ in range(2)]
            drone_id,target_id=scalar("I"),scalar("I")
            folders=[string() for _ in range(4)];quality=scalar("i")
            if folders[1:]!=["rgb","depth","labels.csv"] or not 0<quality<=100:raise ValueError("wrong pinned component schema")
            if obj.path_id==791:
                for _ in range(4):scalar("iq")
                for _ in range(3):scalar("i")
                scalar("6f");scalar("f");scalar("f");scalar("i");scalar("i");scalar("2f")
                for _ in range(7):scalar("f")
            offset=cursor;height=scalar("f")
            if not .1<height<3:raise ValueError("label height not plausible")
            result["components"].append({"asset":obj.assets_file.name,"path_id":obj.path_id,
                "class":"DroneDataCollector" if obj.path_id==791 else "DroneOnlineDataCollector",
                "serialized_target_label_height_m":height,"field_byte_offset":offset,
                "drone_id":drone_id,"target_id":target_id,"component_sha256":hashlib.sha256(raw).hexdigest()})
        if obj.type.name=="Camera":
            t=obj.read_typetree(check_read=False);ptr=t.get("m_GameObject",{})
            result["cameras"].append({"asset":obj.assets_file.name,"path_id":obj.path_id,
                "game_object_name":go_names.get((obj.assets_file.name,ptr.get("m_PathID"))),
                "fov":t.get("field of view",t.get("m_FieldOfView")),
                "near":t.get("near clip plane",t.get("m_NearClipPlane")),
                "far":t.get("far clip plane",t.get("m_FarClipPlane"))})
    if len(result["components"])!=2:raise ValueError("pinned components missing")
    write_json(args.out,result);print(json.dumps(result,ensure_ascii=False,indent=2))
    return 0

if __name__=="__main__":raise SystemExit(main())
