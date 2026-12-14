"""Recreate an isolated D2 native player/config/controller workspace from the pinned release."""
import argparse,json,subprocess,sys
from pathlib import Path
from experiments.d0_reaudit.prepare_runtime import main as prepare_clock


def main():
    p=argparse.ArgumentParser()
    for key in ['official-player-dir','out','mono-root','cecil']:p.add_argument('--'+key,required=True)
    p.add_argument('--config-dir',default=str(Path(__file__).resolve().parents[2]/'configs/coop/d2'))
    a=p.parse_args();root=Path(a.out).resolve();root.mkdir(parents=True,exist_ok=False)
    (root/'snapshots').mkdir();config=Path(a.config_dir)
    prepare_clock(['--official-player-dir',a.official_player_dir,'--out',str(root/'unity_three'),'--mono-root',a.mono_root,'--cecil',a.cecil])
    for name in ['drone_spawn_config.toml','character_spawn_config.toml']:
        (root/'unity_three/Configs'/name).write_bytes((config/name).read_bytes())
    (root/'initial_positions.json').write_bytes((config/'initial_positions.json').read_bytes())
    subprocess.run([sys.executable,'-m','experiments.d2.prepare_world','--runtime',str(root),'--mono-root',a.mono_root],check=True)
    subprocess.run([sys.executable,'-m','experiments.d2.prepare_native','--out',str(root/'controller')],check=True)
    print(json.dumps({'status':'PREPARED_NOT_BUILT_OR_STARTED','runtime':str(root),'next':'Build controller/source with the exact command in controller/provenance.json, configure an isolated ROS environment, then run D2 only. No simulation or physical endpoint was started.','D3_started':False}))

if __name__=='__main__':main()
