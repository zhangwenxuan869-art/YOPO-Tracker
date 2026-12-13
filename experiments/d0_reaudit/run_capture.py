"""Bounded clean-start single-agent supplement. No original source is edited."""
import argparse,os,json,signal,subprocess,sys,time
from pathlib import Path
from experiments.baseline_probe import write_json,sha256,verify_baseline

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--repo",required=True);p.add_argument("--runtime",required=True);p.add_argument("--out",required=True)
    p.add_argument("--max-frames",type=int,default=450);p.add_argument("--tracker-x",type=float,default=45.0)
    p.add_argument("--motion",action="store_true")
    p.add_argument("--distance-shadow",action="store_true")
    p.add_argument("--unity-player")
    args=p.parse_args(argv)
    runtime=Path(args.runtime).resolve();out=Path(args.out).resolve()
    out.mkdir(parents=True,exist_ok=False)
    player=Path(args.unity_player) if args.unity_player else runtime/"unity_autoconnect/Tracker.x86_64"
    meta={"protocol":"fresh controller+dynamics; target and pose stable before policy; independent evaluation before/after",
          "world_id":out.name,"baseline":verify_baseline(args.repo),"argv":vars(args),"source_sha256":sha256(__file__),
          "connection_overlay":json.loads((runtime/"connection_overlay.json").read_text()),
          "start_limits":{"position_error_m":.35,"speed_mps":.25,"stable_seconds":1,"topic_arrival_age_ms":250},
          "original_controller_changed":False,"original_policy_changed":False,
          "runtime_binary_provenance":{name:sha256(player.parent/name) for name in ["Tracker_Data/Managed/UnitySensorsROSRuntime.dll","Tracker_Data/Managed/Assembly-CSharp.dll","Tracker_Data/resources.assets"]}}
    write_json(out/"session_config.json",meta)
    processes=[];handles=[]
    def start(name,command):
        log=(out/(name+".log")).open("xb");handles.append(log)
        proc=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        processes.append((name,proc))
        with (out/"processes.jsonl").open("a") as f:f.write(json.dumps({"name":name,"pid":proc.pid,"command":command,"wall_ns":time.time_ns()})+"\n")
        return proc
    def stop(name,proc):
        if proc.poll() is not None:return
        os.killpg(proc.pid,signal.SIGINT)
        try:proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid,signal.SIGTERM)
            try:proc.wait(timeout=3)
            except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
    stop_file=out/"stop_scribe"
    success=False
    try:
        bridge=start("bridge",["ros2","run","ros_tcp_endpoint","default_server_endpoint","--ros-args","-p","ROS_IP:=127.0.0.1"])
        time.sleep(.5)
        unity=start("unity",[str(player),"-batchmode","-screen-width","960","-screen-height","600","-screen-fullscreen","0","-logFile",str(out/"unity_player.log")])
        controller=start("controller",["ros2","launch","so3_quadrotor_simulator","simulator_attitude_control.launch.py",f"tracker_x:={float(args.tracker_x):.8f}"])
        scribe=start("scribe",[sys.executable,"-m","experiments.d0_reaudit.scribe","--out",str(out/"evaluation"),"--stop-file",str(stop_file),
                               "--expected-drone",str(args.tracker_x),"-50","2"])
        deadline=time.monotonic()+45
        while not (out/"evaluation/start_gate.json").exists():
            if any(proc.poll() is not None for _,proc in processes):raise RuntimeError("startup process exited")
            if time.monotonic()>deadline:raise TimeoutError("valid physical start not established")
            time.sleep(.1)
        gate=json.loads((out/"evaluation/start_gate.json").read_text())
        write_json(out/"accepted_start.json",gate)
        capture_module="experiments.d0_reaudit.distance_probe" if args.distance_shadow else "experiments.d0_reaudit.capture"
        policy=start("policy",[sys.executable,"-m",capture_module,"--repo",args.repo,"--out",str(out/"policy"),
                              "--max-frames",str(args.max_frames),"--session-config",str(out/"session_config.json")])
        while not (out/"policy/events.jsonl").exists():
            if policy.poll() is not None:raise RuntimeError("policy failed before ready")
            time.sleep(.05)
        if args.motion:
            drive=start("drive",[sys.executable,"-m","experiments.d0_reaudit.drive","--out",str(out/"target_script.jsonl"),"--seconds","12"])
        result=policy.wait(timeout=100)
        if result:raise RuntimeError("policy capture failed")
        # Truth continues beyond the last captured frame. No policy command is
        # injected by the evaluator; the simulation is terminated as a whole.
        time.sleep(.6)
        stop_file.write_text("evaluation complete\n")
        if scribe.wait(timeout=8):raise RuntimeError("evaluation stream failed")
        success=True
        write_json(out/"run_result.json",{"status":"CAPTURE_COMPLETE","policy_exit":result,
                   "accepted_start":gate,"full_truth_coverage_requires_timestamp_audit":True})
    finally:
        if not stop_file.exists():stop_file.write_text("orchestrator ending\n")
        for name,proc in reversed(processes):stop(name,proc)
        for log in handles:log.close()
        write_json(out/"process_exits.json",{name:proc.returncode for name,proc in processes})
    return 0 if success else 1

if __name__=="__main__":raise SystemExit(main())
