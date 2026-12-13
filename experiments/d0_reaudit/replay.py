"""Cross-process whole-callback replay against actual现场 recorded commands.
Does not restore checkpoints at each frame or infer missing state.
"""
import argparse,hashlib,json,runpy,sys,inspect
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from experiments.baseline_probe import verify_baseline,write_json
from .trace import state,differences,read_blob,read_array

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--repo",required=True);p.add_argument("--trace",required=True);p.add_argument("--out",required=True)
    args=p.parse_args(argv)
    import torch,rclpy
    from rclpy.serialization import deserialize_message,serialize_message
    from rosidl_runtime_py.utilities import get_message
    from rclpy.time import Time
    root=Path(args.trace)
    events=[json.loads(s) for s in (root/"events.jsonl").read_text().splitlines()]
    assert events[0]["schema"]==2 and events[-1]["kind"]=="session_end" and events[-1]["clean"]
    for i,e in enumerate(events):assert i==e["seq"]
    assert hashlib.sha256((root/"messages.bin").read_bytes()).hexdigest()==events[-1]["data_sha256"]
    meta=events[0]["metadata"];repo=Path(args.repo).resolve();verify_baseline(repo)
    sys.path.insert(0,str(repo/"YOPO"))
    module=runpy.run_path(str(repo/"YOPO/test_yopo_ros.py"),run_name="d0_supplement_replay")
    cls=module["YopoNet"]
    rclpy.init();node=None;errors=[];callbacks=policies=commands=0;max_input_obs_error=0.0
    local={"clocks":[],"policy":None,"commands":[]}
    class FixedTime:
        def time(self):
            e=local["clocks"].pop(0);assert e["clock"]=="wall_seconds"
            return e["value"]
    class Clock:
        def now(self):
            e=local["clocks"].pop(0);assert e["clock"]=="node_ns"
            return Time(nanoseconds=e["value"])
    class Policy:
        def __call__(self,rgbd,obs):
            nonlocal policies,max_input_obs_error
            e=local["policy"];assert e is not None
            image=rgbd.detach().cpu().numpy();body=obs.detach().cpu().numpy()
            assert hashlib.sha256(image.tobytes()).hexdigest()==e["input_rgbd"]["sha256"]
            expected=read_array(root,e["input_obs"])
            max_input_obs_error=max(max_input_obs_error,float(np.max(abs(body-expected))))
            np.testing.assert_allclose(body,expected,atol=1e-6,rtol=1e-6)
            policies+=1
            return tuple(torch.from_numpy(read_array(root,e["outputs"][k])).to(node.device) for k in ("endstate","target","cost","score","time"))
    class Publisher:
        def publish(self,msg):
            nonlocal commands
            expected=local["commands"].pop(0);commands+=1
            assert bytes(serialize_message(msg))==read_blob(root,expected["blob"]),"现场 command bytes differ"
    try:
        node=cls(meta["settings"],str(repo/"YOPO/saved/YOPO_1/epoch50.pth"))
        ready=next(e for e in events if e["kind"]=="node_ready")
        assert not differences(state(node),ready["state"]),"initial state differs"
        node.policy=Policy();node.ctrl_pub=Publisher();node.get_clock=lambda:Clock()
        inspect.unwrap(cls.callback_images).__globals__["time"]=FixedTime()
        i=0
        while i<len(events):
            e=events[i]
            if e["kind"]!="callback_begin":i+=1;continue
            j=i+1
            while j<len(events) and events[j]["kind"]!="callback_end":
                if events[j]["kind"] in ("callback_begin","callback_error"):raise ValueError("bad callback nesting")
                j+=1
            if j==len(events):raise ValueError("unfinished callback")
            end=events[j];inside=events[i+1:j]
            assert end["callback"]==e["callback"]
            delta=differences(state(node),e["state"])
            if delta:raise ValueError("before "+e["method"]+" "+str(delta[:8]))
            local["clocks"]=[v for v in inside if v["kind"]=="clock"]
            local["policy"]=next((v for v in inside if v["kind"]=="policy"),None)
            local["commands"]=[v for v in inside if v["kind"]=="published_command"]
            call_args=[deserialize_message(read_blob(root,v["blob"]),get_message(v["ros_type"])) for v in e["arguments"]]
            getattr(node,e["method"])(*call_args)
            if local["clocks"] or local["commands"]:raise ValueError("unconsumed clock/command events")
            delta=differences(state(node),end["state"])
            if delta:raise ValueError("after "+e["method"]+" "+str(delta[:8]))
            callbacks+=1;i=j+1
        result={"status":"PASS","callbacks":callbacks,"policy_forwards":policies,"现场_commands_equal_bytes":commands,
                "max_observation_input_error":max_input_obs_error,"per_frame_state_restoration":False,
                "network_output_source":"recorded frozen-policy outputs; forward equivalence tested separately",
                "state":"all model/EKF fields including lost_time sentinel, hover deque, trajectory coefficients",
                "errors":errors}
        write_json(args.out,result);print(json.dumps(result,ensure_ascii=False,indent=2));return 0
    finally:
        if node:node.destroy_node()
        rclpy.try_shutdown()

if __name__=="__main__":raise SystemExit(main())
