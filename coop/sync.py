"""M05: capture-time RGB-D pairing, pose interpolation and reset isolation.
Arrival clocks are only used for waiting; integer capture clocks for geometry.
"""
from collections import Counter
from dataclasses import dataclass
import hashlib
import numpy as np
from scipy.spatial.transform import Rotation
from .types import Message,Pose,Frame

@dataclass(frozen=True)
class SyncConfig:
    tolerance_ns:int=10_000_000
    max_pose_span_ns:int=40_000_000
    max_wait_ns:int=100_000_000
    max_extrapolation_ns:int=0
    max_future_ns:int=10_000_000
    reset_guard_ns:int=200_000_000
    capacity:int=32
    pose_capacity:int=128
    def __post_init__(self):
        if min(self.tolerance_ns,self.max_pose_span_ns,self.max_wait_ns,self.max_extrapolation_ns,self.reset_guard_ns,self.max_future_ns)<0:
            raise ValueError("negative timing limit")
        if min(self.capacity,self.pose_capacity)<2:raise ValueError("queue too small")

class Synchronizer:
    def __init__(self,world_id="world",source="drone_0",config=None):
        self.world_id,self.source=world_id,source
        self.config=config or SyncConfig()
        self.epoch=0;self.barrier_ns=0;self.last_capture_ns=-1
        self.images={"rgb":{},"depth":{}};self.poses={};self.seen={}
        self.stats=Counter();self.events=[]

    def reject(self,reason,msg=None,**fields):
        self.stats[reason]+=1
        self.events.append({"reason":reason,"epoch":self.epoch,
                            "capture_ns":msg.capture_ns if msg else None,**fields})

    def reset(self,epoch,barrier_ns):
        if epoch<=self.epoch:raise ValueError("reset epoch must increase")
        self.stats["flushed_images"]+=sum(map(len,self.images.values()))
        self.stats["flushed_poses"]+=len(self.poses)
        self.images={"rgb":{},"depth":{}};self.poses={};self.seen={}
        self.epoch=epoch;self.barrier_ns=int(barrier_ns)+self.config.reset_guard_ns
        self.last_capture_ns=-1;self.stats["resets"]+=1

    def push(self,msg):
        if not isinstance(msg,Message):raise TypeError("tagged Message required")
        if (msg.world_id,msg.source)!=(self.world_id,self.source):
            self.reject("wrong_source",msg);return False
        if msg.epoch!=self.epoch:self.reject("wrong_epoch",msg);return False
        if msg.capture_ns > msg.arrival_ns+self.config.max_future_ns:self.reject("future_stamp",msg);return False
        if msg.capture_ns<self.barrier_ns:self.reject("reset_guard",msg);return False
        # Header clock regression is treated as late data, never as an implicit reset.
        if msg.kind!="odom" and msg.capture_ns<=self.last_capture_ns:
            self.reject("late_image",msg);return False
        if msg.kind=="odom":
            p=msg.payload
            digest=hashlib.sha256(np.r_[p.position,p.quaternion_xyzw,p.velocity].tobytes()).digest()
        else:
            digest=hashlib.sha256(msg.payload.pixels.tobytes()+msg.payload.encoding.encode()).digest()
        if msg.exposure_key in self.seen:
            if self.seen[msg.exposure_key]==digest:self.reject("duplicate",msg)
            else:
                self.reject("timestamp_conflict",msg)
                if msg.kind=="odom":self.poses.pop(msg.capture_ns,None)
                else:self.images[msg.kind].pop(msg.capture_ns,None)
            return False
        self.seen[msg.exposure_key]=digest
        if msg.kind=="odom":
            self.poses[msg.capture_ns]=msg
            while len(self.poses)>self.config.pose_capacity:
                self.poses.pop(min(self.poses));self.stats["pose_queue_overflow"]+=1
        else:
            self.images[msg.kind][msg.capture_ns]=msg
            while len(self.images[msg.kind])>self.config.capacity:
                old=self.images[msg.kind].pop(min(self.images[msg.kind]))
                self.reject("image_queue_overflow",old)
        self.stats["received_"+msg.kind]+=1
        # Bound duplicate metadata as well as payload queues.
        if len(self.seen)>8*(self.config.pose_capacity+2*self.config.capacity):
            cutoff=min(self.poses) if self.poses else self.last_capture_ns
            self.seen={k:v for k,v in self.seen.items() if k[-1]>=cutoff}
        return True

    def pose_at(self,t):
        times=sorted(self.poses)
        i=int(np.searchsorted(times,t))
        if i<len(times) and times[i]==t:
            p=self.poses[t].payload
            return Pose(t,p.position,p.quaternion_xyzw,p.velocity,p.position_covariance),(t,t),False
        if 0<i<len(times):
            lo,hi=times[i-1],times[i]
            if hi-lo>self.config.max_pose_span_ns:return None
            a,b=self.poses[lo].payload,self.poses[hi].payload
            # A physical teleport without a reset is unsafe to interpolate.
            if np.linalg.norm(b.position-a.position)>max(1.0,20*(hi-lo)/1e9):
                return None
            f=(t-lo)/(hi-lo)
            r0,r1=Rotation.from_quat(a.quaternion_xyzw),Rotation.from_quat(b.quaternion_xyzw)
            q=(r0*Rotation.from_rotvec((r0.inv()*r1).as_rotvec()*f)).as_quat()
            cov=np.eye(3)*max(float(np.linalg.eigvalsh(a.position_covariance).max()),float(np.linalg.eigvalsh(b.position_covariance).max()))
            return Pose(t,a.position*(1-f)+b.position*f,q,a.velocity*(1-f)+b.velocity*f,cov),(lo,hi),False
        if times and t>times[-1] and t-times[-1]<=self.config.max_extrapolation_ns:
            a=self.poses[times[-1]].payload
            dt=(t-times[-1])/1e9
            cov=a.position_covariance+np.eye(3)*(6*dt)**2
            return Pose(t,a.position+a.velocity*dt,a.quaternion_xyzw,a.velocity,cov),(times[-1],times[-1]),True
        return None

    def drain(self,now_ns,force=False):
        out=[]
        rgb,depth=self.images["rgb"],self.images["depth"]
        # Consume exact pairs first; reserve any depth that has a queued exact RGB.
        candidates=[(t,t) for t in sorted(set(rgb)&set(depth))]
        for t in sorted(set(rgb)-set(depth)):
            r=rgb[t]
            if not force and now_ns-r.arrival_ns<self.config.max_wait_ns:continue
            options=[d for d in depth if d not in rgb and abs(d-t)<=self.config.tolerance_ns]
            if options:candidates.append((t,min(options,key=lambda d:(abs(d-t),d))))
        # Commit in capture order. A newer exact pair cannot make an older pending
        # image silently reappear: old unresolved frames are explicitly rejected.
        for t,d in sorted(candidates):
            if t not in rgb or d not in depth:continue
            r,z=rgb[t],depth[d]
            pose=self.pose_at(t)
            if pose is None:
                if force or now_ns-r.arrival_ns>=self.config.max_wait_ns:
                    rgb.pop(t);self.reject("pose_unavailable",r)
                continue
            if t<=self.last_capture_ns:
                rgb.pop(t);depth.pop(d);self.reject("late_pair",r);continue
            if abs(d-t)>self.config.tolerance_ns:raise AssertionError("pair tolerance invariant")
            for old in [x for x in rgb if x<t]:
                self.reject("older_unmatched",rgb.pop(old))
            p,bracket,extra=pose
            out.append(Frame(self.world_id,self.source,self.epoch,r,z,p,bracket,int(now_ns),extra))
            rgb.pop(t);depth.pop(d);self.last_capture_ns=t
            self.stats["paired"]+=1;self.stats["exact_pairs" if t==d else "near_pairs"]+=1
        for kind,queue in self.images.items():
            for t in list(queue):
                m=queue[t]
                if force or now_ns-m.arrival_ns>=2*self.config.max_wait_ns:
                    queue.pop(t);self.reject("unpaired_"+kind,m)
        return out

    def require_current(self,frame):
        if frame.epoch!=self.epoch:raise ValueError("old frozen frame consumed after reset")
        return frame
