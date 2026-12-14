"""Build a separately hashed observer-only shared-world player and instrumented plant."""
import argparse,json,os,shutil,subprocess,hashlib
from pathlib import Path
def main():
    p=argparse.ArgumentParser();p.add_argument("--runtime",required=True);p.add_argument("--mono-root",default="/media/wenxuan/YOPO_TRACKERS/deploy-current/toolchain/mono/root/usr");a=p.parse_args();r=Path(a.runtime)
    m=r/"unity_three/Tracker_Data/Managed";mono=Path(a.mono_root)
    cecil=next((mono/"lib/mono/gac/Mono.Cecil").glob("0.11*/Mono.Cecil.dll"))
    env=os.environ.copy();env.update(MONO_PATH=str(mono/"lib/mono/4.5")+":"+str(cecil.parent),MONO_CFG_DIR=str(mono.parent/"etc"),LD_LIBRARY_PATH=str(mono/"lib"))
    run=[str(mono/"bin/mono-sgen"),"--config",str(mono.parent/"etc/mono/config")];cc=run+[str(mono/"lib/mono/4.5/mcs.exe")]
    home=Path(__file__).parent
    refs=["mscorlib.dll","System.dll","System.Core.dll","Assembly-CSharp.dll","UnityEngine.dll","UnityEngine.CoreModule.dll","UnityEngine.JSONSerializeModule.dll"]
    subprocess.run(cc+["-nostdlib","-target:library","-out:"+str(m/"D2.Observer.dll")]+["-r:"+str(m/f) for f in refs]+[str(home/"D2Observer.cs")],env=env,check=True)
    exe=r/"InjectD2Observer.exe";subprocess.run(cc+["-r:"+str(cecil),"-out:"+str(exe),str(home/"InjectD2Observer.cs")],env=env,check=True)
    original=r/"snapshots/Assembly-CSharp.original.dll"
    if not original.exists():shutil.copyfile(m/"Assembly-CSharp.dll",original)
    tmp=m/"Assembly-CSharp.patched";subprocess.run(run+[str(exe),str(original),str(m/"D2.Observer.dll"),str(tmp),str(m)],env=env,check=True);tmp.replace(m/"Assembly-CSharp.dll")
    p=m.parent/"ScriptingAssemblies.json";doc=json.loads(p.read_text())
    if "D2.Observer.dll" not in doc["names"]:doc["names"].append("D2.Observer.dll");doc["types"].append(16)
    p.write_text(json.dumps(doc))
    files=[original,m/"Assembly-CSharp.dll",m/"D2.Observer.dll",m/"UnitySensorsROSRuntime.dll",home/"D2Observer.cs",home/"InjectD2Observer.cs"]
    (r/"world_variant.json").write_text(json.dumps({"observer_only":True,"truth_to_policy":False,"files":[{"path":str(f),"sha256":hashlib.sha256(f.read_bytes()).hexdigest()} for f in files]},indent=2)+"\n")
if __name__=="__main__":main()
