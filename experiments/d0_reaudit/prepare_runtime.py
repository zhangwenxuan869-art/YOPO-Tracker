"""Create a new isolated clock/connection variant from the pinned official player."""
import argparse,os,shutil,struct,subprocess
from pathlib import Path
from experiments.baseline_probe import sha256,write_json

SDK_SHA="c2e494f459fa40efc0946e8fca1b3aad0c3c54ef483f827891bb66e9f25106a5"
ASSET_SHA="ba472ad1475082249b069663acf6bd7939fec8ad03de0847c4565a4f08619a67"

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    for key in ("official-player-dir","out","mono-root","cecil"):p.add_argument("--"+key,required=True)
    a=p.parse_args(argv);source=Path(a.official_player_dir).resolve();out=Path(a.out).resolve()
    managed=Path("Tracker_Data/Managed")
    if sha256(source/managed/"UnitySensorsROSRuntime.dll")!=SDK_SHA:raise ValueError("wrong official SDK")
    resource=source/"Tracker_Data/resources.assets"
    if sha256(resource)!=ASSET_SHA:raise ValueError("wrong pinned resources")
    if out.exists() or source==out or source in out.parents:raise ValueError("new separate directory required")
    shutil.copytree(source,out)
    data=bytearray(resource.read_bytes());needle=struct.pack("<i",9)+b"127.0.0.1"+b"\0"*3+struct.pack("<i",10000)
    if data.count(needle)!=1:raise ValueError("connection layout not unique")
    offset=data.index(needle)+len(needle)
    if offset!=3621172 or data[offset]!=0:raise ValueError("connection layout changed")
    data[offset]=1;(out/"Tracker_Data/resources.assets").write_bytes(data)
    mono=Path(a.mono_root).resolve();cecil=Path(a.cecil).resolve()
    env=os.environ.copy();env.update(MONO_PATH=str(mono/"lib/mono/4.5")+":"+str(cecil.parent),
        MONO_CFG_DIR=str(mono.parent/"etc"),LD_LIBRARY_PATH=str(mono/"lib")+":"+env.get("LD_LIBRARY_PATH",""))
    runner=[str(mono/"bin/mono-sgen"),"--config",str(mono.parent/"etc/mono/config")]
    cs=Path(__file__).with_name("FrameClockPatch.cs");exe=out/"FrameClockPatch.exe"
    subprocess.run(runner+[str(mono/"lib/mono/4.5/mcs.exe"),"-r:"+str(cecil),"-out:"+str(exe),str(cs)],env=env,check=True)
    target=out/managed/"UnitySensorsROSRuntime.dll";tmp=target.with_suffix(".patched")
    subprocess.run(runner+[str(exe),str(source/managed/target.name),str(source/managed/"UnityEngine.CoreModule.dll"),str(tmp)],env=env,check=True)
    tmp.replace(target)
    changed=[str(f.relative_to(source)) for f in source.rglob("*") if f.is_file() and sha256(f)!=sha256(out/f.relative_to(source))]
    if sorted(changed)!=sorted(["Tracker_Data/resources.assets",str(managed/target.name)]):raise ValueError("unexpected changed files")
    write_json(out/"variant_manifest.json",{"source_sdk_sha256":SDK_SHA,"variant_sdk_sha256":sha256(target),
        "source_resource_sha256":ASSET_SHA,"variant_resource_sha256":sha256(out/"Tracker_Data/resources.assets"),
        "connection_byte_offset":offset,"source_cs_sha256":sha256(cs),"changed":changed,
        "clock":"one UTC-gameTime mapping per Unity frame; source software clock, not hardware exposure",
        "network_weights_physics_geometry_unchanged":True})
    return 0
if __name__=="__main__":raise SystemExit(main())
