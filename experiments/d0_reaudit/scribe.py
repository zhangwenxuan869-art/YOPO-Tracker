"""Separate evaluator/raw-stream recorder. Never supplies target truth to the policy."""
import argparse,json,time
from pathlib import Path
import numpy as np
from .trace import Store,ros_type,make_executor,message_info,info_value

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out",required=True);p.add_argument("--stop-file",required=True)
    p.add_argument("--expected-drone",type=float,nargs=3,required=True)
    p.add_argument("--expected-target",type=float,nargs=2,default=[50,-50])
    args=p.parse_args(argv)
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
    from rclpy.serialization import serialize_message
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image,CameraInfo,Imu
    from std_msgs.msg import Bool
    from tf2_msgs.msg import TFMessage
    from geometry_msgs.msg import PoseStamped
    from quadrotor_msgs.msg import PositionCommand,SO3Command
    from mavros_msgs.msg import AttitudeTarget
    store=Store(args.out,{"role":"independent_evaluator_and_raw_topic_monitor","argv":vars(args),
                         "truth_not_forwarded_to_policy":True})
    rclpy.init();node=Node("d0_supplement_independent_scribe")
    latest={};stable_since=None;gate_written=False;last_progress=0
    topics={"/drone_0/odom":Odometry,"/character_0/odom":Odometry,"/drone_0/rgb":Image,"/drone_0/depth":Image,
            "/drone_0/camera_info":CameraInfo,"/respawn":Bool,"/sim/imu":Imu,
            "/so3_control/pos_cmd":PositionCommand,"/so3_cmd":SO3Command,
            "/mavros/setpoint_raw/attitude":AttitudeTarget,"/yopo_net/target_pred":PoseStamped,
            "/yopo_net/target_ekf":PoseStamped,"/tf":TFMessage,"/tf_static":TFMessage}
    subscriptions=[]
    def receive(topic):
        def cb(msg):
            entry_wall=time.time_ns();entry_mono=time.perf_counter_ns()
            info=message_info(msg)
            stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec if hasattr(msg,"header") else None
            store.emit("topic",topic=topic,ros_type=ros_type(msg),sender_header_ns=stamp,callback_entry_wall_ns=entry_wall,callback_entry_monotonic_ns=entry_mono,
                       rclpy_take_wall_ns=info_value(info,"rclpy_take_wall_ns"),dds_received_valid=info_value(info,"received_timestamp")>0,
                       dds_source_ns=info_value(info,"source_timestamp"),dds_received_ns=info_value(info,"received_timestamp"),
                       blob=store.blob(serialize_message(msg)))
            latest[topic]=(msg,time.monotonic_ns())
        return cb
    for topic,kind in topics.items():
        qos=QoSProfile(depth=50,reliability=ReliabilityPolicy.BEST_EFFORT)
        if topic=="/tf_static":qos=QoSProfile(depth=10,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        subscriptions.append(node.create_subscription(kind,topic,receive(topic),qos))
    executor=make_executor();executor.add_node(node)
    start=time.monotonic()
    try:
        while not Path(args.stop_file).exists():
            executor.spin_once(timeout_sec=.03)
            required=("/drone_0/odom","/character_0/odom","/drone_0/rgb","/drone_0/depth")
            ok=all(k in latest and time.monotonic_ns()-latest[k][1]<250_000_000 for k in required)
            observation={}
            if ok:
                drone,target=latest[required[0]][0],latest[required[1]][0]
                p0=drone.pose.pose.position;v=drone.twist.twist.linear;t=target.pose.pose.position
                xyz=np.array([p0.x,p0.y,p0.z]);vel=np.array([v.x,v.y,v.z]);target_xy=np.array([t.x,t.y])
                observation={"drone":xyz.tolist(),"velocity":vel.tolist(),"target_xy":target_xy.tolist(),
                             "expected_drone":args.expected_drone,"expected_target":args.expected_target,
                             "position_error_m":float(np.linalg.norm(xyz-args.expected_drone)),
                             "target_error_m":float(np.linalg.norm(target_xy-args.expected_target))}
                ok=(np.isfinite(np.r_[xyz,vel,target_xy]).all() and np.linalg.norm(xyz-args.expected_drone)<.35
                    and np.linalg.norm(vel)<.25 and np.linalg.norm(target_xy-args.expected_target)<.5 and xyz[2]>.5)
            if ok:
                if stable_since is None:stable_since=time.monotonic()
            else:stable_since=None
            if not gate_written and stable_since is not None and time.monotonic()-stable_since>=1:
                gate={"status":"VALID_START","wall_ns":time.time_ns(),"stable_seconds":time.monotonic()-stable_since,**observation}
                (store.root/"start_gate.json").write_text(json.dumps(gate,indent=2)+"\n")
                store.emit("start_gate",**gate);gate_written=True
            if time.monotonic()-last_progress>.5:
                progress={"wall_ns":time.time_ns(),"gate":gate_written,"observation":observation,
                          "missing_topics":[k for k in required if k not in latest],
                          "ages_ms":{k:(time.monotonic_ns()-latest[k][1])/1e6 for k in required if k in latest}}
                (store.root/"progress.json").write_text(json.dumps(progress))
                last_progress=time.monotonic()
            if time.monotonic()-start>180:raise TimeoutError("scribe/orchestrator timeout")
        store.close(True)
    finally:
        if not store.log.closed:store.close(False)
        node.destroy_node();rclpy.try_shutdown()
    return 0

if __name__=="__main__":raise SystemExit(main())
