"""Timestamped immutable sensor interfaces; evaluation labels have a separate type."""
from dataclasses import dataclass,field
import numpy as np
import hashlib,json

def frozen_array(value, shape=None):
    a=np.array(value,dtype=np.float64,copy=True)
    if shape is not None and a.shape!=shape:raise ValueError("array shape mismatch")
    if not np.isfinite(a).all():raise ValueError("nonfinite sensor state")
    a.setflags(write=False)
    return a

@dataclass(frozen=True,slots=True)
class Pose:
    stamp_ns:int
    position:np.ndarray
    quaternion_xyzw:np.ndarray
    velocity:np.ndarray
    position_covariance:np.ndarray=field(default_factory=lambda:np.zeros((3,3)))
    def __post_init__(self):
        for name,size in (("position",3),("quaternion_xyzw",4),("velocity",3)):
            object.__setattr__(self,name,frozen_array(getattr(self,name),(size,)))
        if abs(np.linalg.norm(self.quaternion_xyzw)-1)>1e-3:raise ValueError("invalid quaternion norm")
        cov=frozen_array(self.position_covariance,(3,3))
        if not np.allclose(cov,cov.T) or np.linalg.eigvalsh(cov).min() < -1e-10:raise ValueError("invalid covariance")
        object.__setattr__(self,"position_covariance",cov)

@dataclass(frozen=True,slots=True)
class Image:
    encoding:str
    pixels:np.ndarray
    def __post_init__(self):
        a=np.array(self.pixels,copy=True)
        expected={"rgb8":3,"bgr8":3,"16UC1":1,"32FC1":1}
        if self.encoding not in expected:raise ValueError("invalid encoding")
        channels=expected[self.encoding]
        if (channels==3 and (a.ndim!=3 or a.shape[2]!=3)) or (channels==1 and a.ndim!=2):
            raise ValueError("invalid image dimensions")
        if self.encoding in ("rgb8","bgr8") and a.dtype!=np.uint8:raise ValueError("RGB must be uint8")
        if self.encoding=="16UC1" and (a.dtype.kind!="u" or a.dtype.itemsize!=2):raise ValueError("depth type")
        if self.encoding=="32FC1" and (a.dtype.kind!="f" or a.dtype.itemsize!=4):raise ValueError("depth type")
        a.setflags(write=False);object.__setattr__(self,"pixels",a)

@dataclass(frozen=True,slots=True)
class Message:
    world_id:str
    source:str
    epoch:int
    seq:int
    kind:str
    capture_ns:int
    arrival_ns:int
    payload:object
    calib_id:str="legacy"
    world_epoch:int=0
    def __post_init__(self):
        if self.world_epoch<0 or self.epoch<0 or self.seq<0 or self.capture_ns<0 or self.arrival_ns<0:raise ValueError("negative clock/identity")
        if self.kind not in ("rgb","depth","odom"):raise ValueError("unknown stream")
        if self.kind=="odom" and not isinstance(self.payload,Pose):raise TypeError("odometry payload")
        if self.kind!="odom" and not isinstance(self.payload,Image):raise TypeError("image payload")
        if self.kind=="odom" and self.payload.stamp_ns!=self.capture_ns:raise ValueError("pose timestamp mismatch")
    @property
    def exposure_key(self):return (self.world_id,self.world_epoch,self.epoch,self.source,self.kind,self.capture_ns)

@dataclass(frozen=True,slots=True)
class Stamp:
    world_id:str
    source:str
    epoch:int
    seq:int
    capture_ns:int
    calib_id:str="legacy"
    world_epoch:int=0
    @property
    def key(self):return (self.world_id,self.world_epoch,self.epoch,self.source,self.seq)

@dataclass(frozen=True,slots=True)
class PoseSnapshot:
    tag:Stamp
    value:Pose
    def __post_init__(self):
        if self.tag.capture_ns!=self.value.stamp_ns:raise ValueError("snapshot clock mismatch")
    @property
    def stamp_ns(self):return self.value.stamp_ns
    @property
    def position(self):return self.value.position
    @property
    def quaternion_xyzw(self):return self.value.quaternion_xyzw
    @property
    def velocity(self):return self.value.velocity
    @property
    def position_covariance(self):return self.value.position_covariance

@dataclass(frozen=True,slots=True)
class Frame:
    world_id:str
    source:str
    epoch:int
    rgb:Message
    depth:Message
    pose:PoseSnapshot
    bracket_ns:tuple
    ready_ns:int
    extrapolated:bool=False
    def __post_init__(self):
        if any((m.world_id,m.source,m.epoch)!=(self.world_id,self.source,self.epoch) for m in (self.rgb,self.depth)):
            raise ValueError("mixed identity")
        if not isinstance(self.pose,PoseSnapshot) or self.pose.tag!=self.tag:
            raise ValueError("pose provenance differs from exposure")
        if self.depth.world_epoch!=self.rgb.world_epoch:raise ValueError("mixed world epoch")
        if self.depth.calib_id!=self.rgb.calib_id:raise ValueError("mixed calibration")
        if self.ready_ns<max(self.rgb.arrival_ns,self.depth.arrival_ns):raise ValueError("frame ready before input arrived")
    @property
    def tag(self):return Stamp(self.world_id,self.source,self.epoch,self.rgb.seq,self.rgb.capture_ns,self.rgb.calib_id,self.rgb.world_epoch)
    @property
    def world_epoch(self):return self.rgb.world_epoch
    @property
    def key(self):return self.tag.key
    @property
    def fingerprint(self):
        h=hashlib.sha256(json.dumps([self.key,self.rgb.capture_ns,self.depth.capture_ns,self.rgb.calib_id,self.rgb.payload.encoding,self.depth.payload.encoding,self.bracket_ns]).encode())
        for a in (self.rgb.payload.pixels,self.depth.payload.pixels,self.pose.position,self.pose.quaternion_xyzw,self.pose.velocity,self.pose.position_covariance):h.update(a.tobytes())
        return h.hexdigest()

@dataclass(frozen=True,slots=True)
class EvalLabels:
    """Only sensor generators/evaluators receive this, never the policy input."""
    target_position:np.ndarray
    segmentation:object=None
