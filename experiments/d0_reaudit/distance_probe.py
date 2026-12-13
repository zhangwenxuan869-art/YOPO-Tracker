"""Fixed-pose forest range diagnostic using frozen weights and strict input alignment.
No PositionCommand publisher: the original controller remains in its hover branch.
"""
import argparse,json,sys,time
from pathlib import Path
import numpy as np
from experiments.baseline_probe import load_policy,verify_baseline,sha256
from .trace import Store,ros_type,make_executor,message_info,info_value
from .cdr import image,odometry
from .math import preprocess,observation,decode
from .ekf import LegacyEKF
from coop.types import Message,Image as SensorImage,Pose
from coop.sync import Synchronizer,SyncConfig

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--repo",required=True);p.add_argument("--out",required=True);p.add_argument("--session-config",required=True)
    p.add_argument("--max-frames",type=int,default=45)
    args=p.parse_args(argv)
    import torch,rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import Image as ROSImage
    from nav_msgs.msg import Odometry
    policy,cfg=load_policy(args.repo,"cuda")
    rclpy.init();node=Node("d0_controlled_distance_shadow")
    store=Store(args.out,{"protocol":"static_pose_shadow","baseline":verify_baseline(args.repo),"source_sha256":sha256(__file__),
                         "actual_parameters":vars(args),"session_config":json.loads(Path(args.session_config).read_text()),
                         "publishes_control":False,"reference_acceleration":[0,0,0],"target_truth_used_by_policy":False})
    sync=Synchronizer(config=SyncConfig(max_wait_ns=150_000_000))
    refs={};seq=0;frames=0;ekf=LegacyEKF()
    def receive(kind):
        def cb(msg):
            nonlocal seq
            arrival=time.time_ns();raw=serialize_message(msg);info=message_info(msg)
            item=odometry(raw) if kind=="odom" else image(raw)
            stamp=item["stamp_ns"];ref=store.blob(raw);refs[(kind,stamp)]=ref
            store.emit("input",topic={"/rgb":"/drone_0/rgb"}.get("/"+kind,"/drone_0/"+kind),
                       ros_type=ros_type(msg),sender_header_ns=stamp,dds_source_ns=info_value(info,"source_timestamp"),
                       dds_received_ns=info_value(info,"received_timestamp"),blob=ref)
            value=Pose(stamp,item["position"],item["quaternion_xyzw"],item["velocity"]) if kind=="odom" else SensorImage(item["encoding"],item["pixels"])
            sync.push(Message("world","drone_0",0,seq,kind,stamp,arrival,value));seq+=1
        return cb
    qos=QoSProfile(depth=30,reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(ROSImage,"/drone_0/rgb",receive("rgb"),qos)
    node.create_subscription(ROSImage,"/drone_0/depth",receive("depth"),qos)
    node.create_subscription(Odometry,"/drone_0/odom",receive("odom"),QoSProfile(depth=50,reliability=ReliabilityPolicy.BEST_EFFORT))
    executor=make_executor();executor.add_node(node)
    deadline=time.monotonic()+30;clean=False
    try:
        while frames<args.max_frames:
            if time.monotonic()>deadline:raise TimeoutError("not enough aligned diagnostic frames")
            executor.spin_once(timeout_sec=.01)
            for f in sync.drain(time.time_ns()):
                rgb={"pixels":f.rgb.payload.pixels,"encoding":f.rgb.payload.encoding}
                dep={"pixels":f.depth.payload.pixels,"encoding":f.depth.payload.encoding}
                tensor=preprocess(rgb,dep)
                pose={"position":f.pose.position,"quaternion_xyzw":f.pose.quaternion_xyzw,"velocity":f.pose.velocity}
                obs=observation(pose,np.zeros(3))
                with torch.inference_mode():
                    output=policy(torch.from_numpy(tensor).cuda(),torch.from_numpy(obs).cuda())
                    values={k:v.cpu().numpy() for k,v in zip(("endstate","target","cost","score","time"),output)}
                decoded=decode(values,pose)
                raw_indices=np.flatnonzero(decoded["score"]>.9)
                raw_id=int(raw_indices[np.argmin(decoded["cost"][raw_indices])]) if len(raw_indices) else None
                chosen,accepted=ekf.step(decoded["target_world"],decoded["cost"],decoded["score"])
                store.emit("diagnostic_frame",frame=frames,capture_ns=f.rgb.capture_ns,depth_ns=f.depth.capture_ns,
                           ready_ns=f.ready_ns,pose_bracket_ns=list(f.bracket_ns),
                           pose={k:store.array(v) for k,v in pose.items()},
                           rgb_blob=refs[("rgb",f.rgb.capture_ns)],depth_blob=refs[("depth",f.depth.capture_ns)],
                           input_obs=store.array(obs),outputs={k:store.array(v) for k,v in values.items()},
                           raw_accepted=bool(len(raw_indices)),raw_id=raw_id,legacy_accepted=bool(accepted),legacy_id=chosen,
                           raw_target=decoded["target_world"][:,raw_id].tolist() if raw_id is not None else None,
                           legacy_target=decoded["target_world"][:,chosen].tolist() if accepted else None,
                           inference_clock="source header aligned, no claim of hardware exposure",
                           max_score=float(decoded["score"].max()))
                frames+=1
                if frames>=args.max_frames:break
        store.emit("sync_summary",stats=dict(sync.stats),events=sync.events)
        clean=True;return 0
    finally:store.close(clean);node.destroy_node();rclpy.try_shutdown()

if __name__=="__main__":raise SystemExit(main())
