"""M05: causal bounded reordering, freshness, provenance and reset isolation."""
from collections import Counter,OrderedDict,deque
from dataclasses import dataclass
import hashlib
import numpy as np
from scipy.spatial.transform import Rotation
from .types import Message,Pose,Frame,Stamp,PoseSnapshot

@dataclass(frozen=True)
class SyncConfig:
    tolerance_ns:int=10_000_000
    max_pose_span_ns:int=40_000_000
    max_wait_ns:int=100_000_000  # payload cleanup, NOT approximate-pair hold time
    reorder_wait_ns:int=5_000_000
    max_frame_age_ns:int=75_000_000
    max_extrapolation_ns:int=0
    max_future_ns:int=10_000_000
    reset_guard_ns:int=200_000_000
    capacity:int=32
    pose_capacity:int=128
    metadata_capacity:int=1024
    event_capacity:int=512
    exact_only:bool=False
    def __post_init__(self):
        clocks=[self.tolerance_ns,self.max_pose_span_ns,self.max_wait_ns,self.reorder_wait_ns,
            self.max_frame_age_ns,self.max_extrapolation_ns,self.reset_guard_ns,self.max_future_ns]
        if min(clocks)<0 or self.reorder_wait_ns>30_000_000 or self.max_extrapolation_ns>10_000_000:
            raise ValueError("invalid timing budget")
        if min(self.capacity,self.pose_capacity,self.metadata_capacity,self.event_capacity)<2:raise ValueError("queue too small")

class Synchronizer:
    def __init__(self,world_id="world",source="drone_0",config=None,calib_id="legacy",event_sink=None):
        self.world_id,self.source,self.calib_id=world_id,source,calib_id
        self.event_sink=event_sink
        self.config=config or SyncConfig();self.epoch=0;self.world_epoch=0;self.barrier_ns=0;self.last_capture_ns=-1
        self.images={"rgb":{},"depth":{}};self.poses={}
        self.seen=OrderedDict();self.sequences=OrderedDict();self.retired=Counter()
        self.stats=Counter();self.events=deque(maxlen=self.config.event_capacity)
        self.consumed=OrderedDict()

    def reject(self,reason,msg=None,**fields):
        self.stats[reason]+=1
        self.events.append({"reason":reason,"epoch":self.epoch,"capture_ns":msg.capture_ns if msg else None,**fields})
        self.stats["diagnostic_events_total"]+=1
        if self.event_sink is not None:self.event_sink(self.events[-1].copy())

    def _drop(self,kind,t,reason):
        msg=self.images[kind].pop(t);self.stats["dropped_"+kind]+=1;self.reject(reason,msg)

    def reset(self,epoch,barrier_ns,world_epoch=None):
        if world_epoch is not None and world_epoch<self.world_epoch:raise ValueError("world epoch cannot regress")
        if world_epoch is not None:self.world_epoch=int(world_epoch)
        if epoch<=self.epoch:raise ValueError("reset epoch must increase")
        self.stats["flushed_images"]+=sum(map(len,self.images.values()))
        self.stats["flushed_poses"]+=len(self.poses)
        for kind,q in self.images.items():
            for t in list(q):self._drop(kind,t,"reset_flush_"+kind)
        self.stats["evicted_odom"]+=len(self.poses)
        self.poses={};self.seen.clear();self.sequences.clear();self.retired.clear();self.consumed.clear()
        self.epoch=epoch;self.barrier_ns=int(barrier_ns)+self.config.reset_guard_ns
        self.last_capture_ns=-1;self.stats["resets"]+=1

    def push(self,msg):
        if not isinstance(msg,Message):raise TypeError("tagged Message required")
        self.stats["input_"+msg.kind]+=1
        def bad(reason):
            self.stats["push_rejected_"+msg.kind]+=1;self.reject(reason,msg);return False
        if (msg.world_id,msg.source)!=(self.world_id,self.source):return bad("wrong_source")
        if msg.epoch!=self.epoch or msg.world_epoch!=self.world_epoch:return bad("wrong_epoch")
        if msg.calib_id!=self.calib_id:return bad("wrong_calibration")
        if msg.capture_ns>msg.arrival_ns+self.config.max_future_ns:return bad("future_stamp")
        if msg.arrival_ns-msg.capture_ns>self.config.max_frame_age_ns:return bad("stale_on_arrival")
        if msg.capture_ns<self.barrier_ns:return bad("reset_guard")
        if msg.kind!="odom" and msg.capture_ns<=self.last_capture_ns:return bad("late_image")
        if msg.kind=="odom":
            p=msg.payload;raw=np.r_[p.position,p.quaternion_xyzw,p.velocity,p.position_covariance.ravel()].tobytes()
        else:raw=msg.payload.pixels.tobytes()+msg.payload.encoding.encode()
        digest=hashlib.sha256(raw).digest();key=(msg.kind,msg.seq)
        if key in self.sequences:
            if self.sequences[key]!=(msg.capture_ns,digest):return bad("sequence_conflict")
            return bad("duplicate")
        if msg.seq<=self.retired.get(msg.kind,-1):return bad("retired_sequence")
        if msg.exposure_key in self.seen:
            return bad("timestamp_conflict" if self.seen[msg.exposure_key]!=(msg.seq,digest) else "duplicate")
        self.seen[msg.exposure_key]=(msg.seq,digest);self.sequences[key]=(msg.capture_ns,digest)
        while len(self.seen)>self.config.metadata_capacity:self.seen.popitem(last=False)
        while len(self.sequences)>self.config.metadata_capacity:
            (kind,seq),_=self.sequences.popitem(last=False);self.retired[kind]=max(seq,self.retired.get(kind,-1))
        if msg.kind=="odom":
            self.poses[msg.capture_ns]=msg
            while len(self.poses)>self.config.pose_capacity:
                self.poses.pop(min(self.poses));self.stats["pose_queue_overflow"]+=1;self.stats["evicted_odom"]+=1
        else:
            self.images[msg.kind][msg.capture_ns]=msg
            while len(self.images[msg.kind])>self.config.capacity:self._drop(msg.kind,min(self.images[msg.kind]),"image_queue_overflow")
        self.stats["received_"+msg.kind]+=1
        return True

    def pose_at(self,t,now_ns=None):
        times=sorted(k for k,m in self.poses.items() if now_ns is None or m.arrival_ns<=now_ns)
        i=int(np.searchsorted(times,t))
        if i<len(times) and times[i]==t:
            p=self.poses[t].payload
            return Pose(t,p.position,p.quaternion_xyzw,p.velocity,p.position_covariance),(t,t),False
        if 0<i<len(times):
            lo,hi=times[i-1],times[i]
            if hi-lo>self.config.max_pose_span_ns:return None
            a,b=self.poses[lo].payload,self.poses[hi].payload
            if np.linalg.norm(b.position-a.position)>max(1.,20*(hi-lo)/1e9):return None
            f=(t-lo)/(hi-lo);r0,r1=Rotation.from_quat(a.quaternion_xyzw),Rotation.from_quat(b.quaternion_xyzw)
            q=(r0*Rotation.from_rotvec((r0.inv()*r1).as_rotvec()*f)).as_quat()
            cov=np.eye(3)*max(np.linalg.eigvalsh(a.position_covariance).max(),np.linalg.eigvalsh(b.position_covariance).max())
            return Pose(t,a.position*(1-f)+b.position*f,q,a.velocity*(1-f)+b.velocity*f,cov),(lo,hi),False
        if times and 0<t-times[-1]<=self.config.max_extrapolation_ns:
            a=self.poses[times[-1]].payload;dt=(t-times[-1])/1e9
            return Pose(t,a.position+a.velocity*dt,a.quaternion_xyzw,a.velocity,a.position_covariance+np.eye(3)*(6*dt)**2),(times[-1],times[-1]),True
        return None

    def drain(self,now_ns,force=False):
        now_ns=int(now_ns);out=[];rgb,depth=self.images["rgb"],self.images["depth"]
        for kind,q in self.images.items():
            for t,m in list(q.items()):
                if m.arrival_ns<=now_ns and now_ns-min(t,m.capture_ns)>self.config.max_frame_age_ns:
                    self._drop(kind,t,"expired_"+kind)
        available={k:{t for t,m in q.items() if m.arrival_ns<=now_ns} for k,q in self.images.items()}
        for t in sorted(available["rgb"]):
            if t not in rgb:continue
            r=rgb[t];exact=t in available["depth"] and t in depth
            d=t if exact else None
            if not exact and not self.config.exact_only and (force or now_ns-r.arrival_ns>=self.config.reorder_wait_ns):
                choices=[x for x in available["depth"] if x in depth and x not in available["rgb"] and abs(x-t)<=self.config.tolerance_ns]
                if choices:d=min(choices,key=lambda x:(abs(x-t),x))
            if d is None:continue
            z=depth[d]
            if now_ns-min(t,d)>self.config.max_frame_age_ns:continue
            aligned=self.pose_at(t,now_ns)
            if aligned is None:
                if force:self._drop("rgb",t,"pose_unavailable")
                continue
            if t<=self.last_capture_ns:
                self._drop("rgb",t,"late_pair");self._drop("depth",d,"late_pair_depth");continue
            for old in [x for x in rgb if x<t and rgb[x].arrival_ns<=now_ns]:self._drop("rgb",old,"older_unmatched")
            pose,bracket,extra=aligned;tag=Stamp(self.world_id,self.source,self.epoch,r.seq,t,self.calib_id,self.world_epoch)
            out.append(Frame(self.world_id,self.source,self.epoch,r,z,PoseSnapshot(tag,pose),bracket,now_ns,extra))
            rgb.pop(t);depth.pop(d);self.last_capture_ns=t
            self.stats["paired"]+=1;self.stats["exact_pairs" if t==d else "near_pairs"]+=1
            self.stats["consumed_rgb"]+=1;self.stats["consumed_depth"]+=1
        for kind,q in self.images.items():
            for t,m in list(q.items()):
                if m.arrival_ns<=now_ns and (force or now_ns-m.arrival_ns>=self.config.max_wait_ns):self._drop(kind,t,"unpaired_"+kind)
        return out

    def require_current(self,frame,now_ns=None,consume=False,max_age_ns=None):
        if not isinstance(frame,Frame) or (frame.world_id,frame.source,frame.epoch,frame.world_epoch)!=(self.world_id,self.source,self.epoch,self.world_epoch):
            self.reject("consume_identity_mismatch");raise ValueError("foreign/old frozen frame")
        now=frame.ready_ns if now_ns is None else int(now_ns)
        if frame.rgb.calib_id!=self.calib_id or frame.rgb.capture_ns<self.barrier_ns:
            self.reject("consume_calibration_reset");raise ValueError("calibration or reset boundary")
        if frame.ready_ns>now or now-min(frame.rgb.capture_ns,frame.depth.capture_ns)>(self.config.max_frame_age_ns if max_age_ns is None else max_age_ns):
            self.reject("consume_stale_or_future");raise ValueError("frame not currently available/fresh")
        if consume:
            if frame.key in self.consumed:self.reject("consume_replay");raise ValueError("result already consumed")
            self.consumed[frame.key]=frame.rgb.capture_ns
            while len(self.consumed)>self.config.metadata_capacity:self.consumed.popitem(last=False)
        return frame

    def accounting(self):
        result={}
        for k,q in self.images.items():
            received=self.stats["received_"+k];disposed=self.stats["consumed_"+k]+self.stats["dropped_"+k]+len(q)
            result[k]={"offered":self.stats["input_"+k],"admitted":received,"push_rejected":self.stats["push_rejected_"+k],
                "consumed":self.stats["consumed_"+k],"dropped":self.stats["dropped_"+k],"queued":len(q),
                "balanced":received==disposed and self.stats["input_"+k]==received+self.stats["push_rejected_"+k]}
        return result
