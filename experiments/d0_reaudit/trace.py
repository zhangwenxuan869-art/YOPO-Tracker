"""Complete callback/clock/state recording and independent-process replay support.
The frozen original ROS methods still run once. Evaluation topics are not model inputs.
"""
import hashlib,json,math,time,inspect
from pathlib import Path
from collections import deque
import numpy as np
from experiments.baseline_probe import sha256

INFO_BY_MESSAGE = {}

def info_value(info,key):
    return int(info.get(key,0) if isinstance(info,dict) else getattr(info,key,0))

def message_info(msg):
    return INFO_BY_MESSAGE.pop(id(msg),{})

def make_executor():
    from rclpy.executors import SingleThreadedExecutor
    class InfoExecutor(SingleThreadedExecutor):
        def _take_subscription(self,sub):
            with sub.handle:
                result=sub.handle.take_message(sub.msg_type,sub.raw)
                if result is not None:
                    info=dict(result[1]) if isinstance(result[1],dict) else result[1]
                    if isinstance(info,dict):
                        info["rclpy_take_wall_ns"]=time.time_ns()
                        info["rclpy_take_monotonic_ns"]=time.perf_counter_ns()
                    INFO_BY_MESSAGE[id(result[0])]=info
                    return result[0]
            return None
    return InfoExecutor()

MODEL_FIELDS=("odom_init","desire_init","last_yaw","desire_pos","desire_vel","desire_acc","ctrl_time","traj_time",
 "target","target_seen","last_trajectory_tracking","searching","search_yaw_sign","search_yaw_dot","hovering",
 "hover_buf","hover_anchor","ekf_target","Rotation_wc","time_forward","time_process","time_prepare",
 "time_interpolation","time_visualize","count")

def encode(value):
    if value is None or isinstance(value,(str,bool,int)):return value
    if isinstance(value,np.ndarray):
        return {"type":"ndarray","dtype":value.dtype.str,"shape":list(value.shape),"values":encode(value.tolist())}
    if isinstance(value,np.generic):return encode(value.item())
    if isinstance(value,float):
        if math.isnan(value):raise ValueError("NaN in replay state")
        if math.isfinite(value):return value
        return {"type":"nonfinite","value":"positive_infinity" if value>0 else "negative_infinity" if value<0 else "nan"}
    if isinstance(value,deque):return {"type":"deque","maxlen":value.maxlen,"values":[encode(x) for x in value]}
    if isinstance(value,tuple):return {"type":"tuple","values":[encode(x) for x in value]}
    if isinstance(value,list):return [encode(x) for x in value]
    if isinstance(value,dict):return {str(k):encode(v) for k,v in value.items()}
    raise TypeError(f"unsupported replay state {type(value)}")

def decode(value):
    if isinstance(value,list):return [decode(v) for v in value]
    if not isinstance(value,dict):return value
    kind=value.get("type")
    if kind=="ndarray":return np.array(decode(value["values"]),dtype=value["dtype"]).reshape(value["shape"])
    if kind=="nonfinite":return {"positive_infinity":float("inf"),"negative_infinity":float("-inf"),"nan":float("nan")}[value["value"]]
    if kind=="deque":return deque((decode(x) for x in value["values"]),maxlen=value["maxlen"])
    if kind=="tuple":return tuple(decode(x) for x in value["values"])
    return {k:decode(v) for k,v in value.items()}

def state(node):
    model={k:encode(getattr(node,k)) for k in MODEL_FIELDS if hasattr(node,k)}
    ekf=encode(vars(node.EKF))
    polys={}
    for axis in "xyz":
        obj=getattr(node,"optimal_poly_"+axis,None)
        polys[axis]=encode(vars(obj)) if obj is not None else None
    result={"model":model,"ekf":ekf,"polynomials":polys,"lost_time_initialized":bool(np.isfinite(node.EKF.lost_time))}
    if hasattr(node,"odom"):
        from rclpy.serialization import serialize_message
        result["odometry_cdr_sha256"]=hashlib.sha256(serialize_message(node.odom)).hexdigest()
    return result

def differences(a,b,path="",atol=1e-10):
    if isinstance(a,dict) and isinstance(b,dict):
        if set(a)!=set(b):return [path+": keys"]
        return [e for k in a for e in differences(a[k],b[k],path+"/"+k,atol)]
    if isinstance(a,list) and isinstance(b,list):
        if len(a)!=len(b):return [path+": length"]
        return [e for i,(x,y) in enumerate(zip(a,b)) for e in differences(x,y,path+"/"+str(i),atol)]
    if isinstance(a,(int,float)) and not isinstance(a,bool) and isinstance(b,(int,float)):
        if a==b:return []  # exact values (including infinities) already satisfy isclose
        return [] if np.isclose(a,b,atol=atol,rtol=1e-10,equal_nan=False) else [path+": value"]
    return [] if a==b else [path+": value"]

class Store:
    def __init__(self,out,meta):
        self.root=Path(out);self.root.mkdir(parents=True,exist_ok=False)
        self.log=(self.root/"events.jsonl").open("x",buffering=1)
        self.data=(self.root/"messages.bin").open("xb")
        self.seen={};self.seq=0;self.callback=None;self.images=0;self.epoch=0
        self.emit("session_start",schema=2,metadata=meta)
    def emit(self,kind,**kw):
        row={"seq":self.seq,"kind":kind,"wall_ns":time.time_ns(),"monotonic_ns":time.perf_counter_ns(),
             "epoch":self.epoch,"callback":self.callback,**kw}
        self.log.write(json.dumps(row,allow_nan=False,separators=(",",":"))+"\n")
        self.seq+=1
        return row
    def blob(self,data):
        data=bytes(data);digest=hashlib.sha256(data).hexdigest()
        if digest in self.seen:return self.seen[digest]
        offset=self.data.tell();self.data.write(data)
        row={"offset":offset,"bytes":len(data),"sha256":digest};self.seen[digest]=row
        return row
    def array(self,a):
        a=np.ascontiguousarray(a)
        return {"dtype":a.dtype.str,"shape":list(a.shape),"blob":self.blob(a.tobytes())}
    def close(self,clean):
        self.data.flush();self.data.close()
        self.emit("session_end",clean=clean,callbacks_images=self.images,
                  data_bytes=(self.root/"messages.bin").stat().st_size,
                  data_sha256=sha256(self.root/"messages.bin"))
        self.log.close()

def read_blob(root,ref):
    with (Path(root)/"messages.bin").open("rb") as f:f.seek(ref["offset"]);raw=f.read(ref["bytes"])
    if len(raw)!=ref["bytes"] or hashlib.sha256(raw).hexdigest()!=ref["sha256"]:
        raise ValueError("trace blob integrity failed")
    return raw

def read_array(root,ref):
    return np.frombuffer(read_blob(root,ref["blob"]),dtype=ref["dtype"]).reshape(ref["shape"]).copy()

def ros_type(msg):
    return type(msg).__module__.split(".")[0]+"/msg/"+type(msg).__name__

class FinishCapture(Exception):pass

def install(cls,store,max_frames):
    from rclpy.serialization import serialize_message
    original={name:getattr(cls,name) for name in ("__init__","callback_odometry","callback_images","callback_respawn","control_pub")}
    globals_=inspect.unwrap(original["callback_images"]).__globals__
    real_time=globals_["time"]
    current_node={"node":None}
    class TimeProxy:
        def time(self):
            result=real_time.time()
            if store.callback is not None:store.emit("clock",clock="wall_seconds",value=result)
            return result
    class ClockProxy:
        def __init__(self,clock):self.clock=clock
        def __getattr__(self,name):return getattr(self.clock,name)
        def now(self):
            value=self.clock.now()
            if store.callback is not None:store.emit("clock",clock="node_ns",value=value.nanoseconds)
            return value
    globals_["time"]=TimeProxy()

    def wrapped(name):
        def method(node,*args,**kwargs):
            if store.callback is not None:raise RuntimeError("unexpected nested decision callback")
            refs=[{"ros_type":ros_type(a),"blob":store.blob(serialize_message(a))} for a in args]
            if name=="callback_respawn" and args[0].data:store.epoch+=1
            callback=store.seq
            store.callback=callback
            store.emit("callback_begin",method=name,arguments=refs,state=state(node))
            try:result=original[name](node,*args,**kwargs)
            except BaseException as exc:
                store.emit("callback_error",error=repr(exc));store.callback=None;raise
            store.emit("callback_end",method=name,state=state(node))
            store.callback=None
            if name=="callback_images":
                store.images+=1
                if store.images>=max_frames:raise FinishCapture()
            return result
        return method
    for name in original:
        if name!="__init__":setattr(cls,name,wrapped(name))
    def init(node,*args,**kwargs):
        original["__init__"](node,*args,**kwargs)
        current_node["node"]=node
        real_clock=node.get_clock
        node.get_clock=lambda:ClockProxy(real_clock())
        def forward(module,inputs,outputs):
            rgbd=inputs[0].detach().cpu().numpy();obs=inputs[1].detach().cpu().numpy()
            store.emit("policy",input_rgbd={"dtype":rgbd.dtype.str,"shape":list(rgbd.shape),
                        "sha256":hashlib.sha256(rgbd.tobytes()).hexdigest()},
                        input_obs=store.array(obs),
                        outputs={k:store.array(v.detach().cpu().numpy()) for k,v in zip(("endstate","target","cost","score","time"),outputs)})
        node.policy.register_forward_hook(forward)
        real_publisher=node.ctrl_pub
        class Publisher:
            def __getattr__(self,name):return getattr(real_publisher,name)
            def publish(self,msg):
                raw=serialize_message(msg)
                result=real_publisher.publish(msg)
                store.emit("published_command",ros_type=ros_type(msg),blob=store.blob(raw))
                return result
        node.ctrl_pub=Publisher()
        store.emit("node_ready",state=state(node))
    cls.__init__=init
    def restore():
        for name,method in original.items():setattr(cls,name,method)
        globals_["time"]=real_time
    return restore

def install_ingress(cls,store):
    from rclpy.node import Node
    from rclpy.serialization import serialize_message
    original=Node.create_subscription
    def create(node,msg_type,topic,callback,*args,**kwargs):
        if isinstance(node,cls):
            def receive(msg):
                entry_wall=time.time_ns();entry_mono=time.perf_counter_ns()
                info=message_info(msg)
                store.emit("input",topic=topic,ros_type=ros_type(msg),callback_entry_wall_ns=entry_wall,callback_entry_monotonic_ns=entry_mono,
                    rclpy_take_wall_ns=info_value(info,"rclpy_take_wall_ns"),dds_received_valid=info_value(info,"received_timestamp")>0,
                    sender_header_ns=(msg.header.stamp.sec*10**9+msg.header.stamp.nanosec) if hasattr(msg,"header") else None,
                    dds_source_ns=info_value(info,"source_timestamp"),
                    dds_received_ns=info_value(info,"received_timestamp"),
                    blob=store.blob(serialize_message(msg)))
                return callback(msg)
            return original(node,msg_type,topic,receive,*args,**kwargs)
        return original(node,msg_type,topic,callback,*args,**kwargs)
    Node.create_subscription=create
    return lambda:setattr(Node,"create_subscription",original)
