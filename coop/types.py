"""Timestamped immutable sensor interfaces; evaluation labels have a separate type."""
from dataclasses import dataclass,field
import numpy as np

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
    def __post_init__(self):
        if self.epoch<0 or self.seq<0 or self.capture_ns<0 or self.arrival_ns<0:raise ValueError("negative clock/identity")
        if self.kind not in ("rgb","depth","odom"):raise ValueError("unknown stream")
        if self.kind=="odom" and not isinstance(self.payload,Pose):raise TypeError("odometry payload")
        if self.kind!="odom" and not isinstance(self.payload,Image):raise TypeError("image payload")
        if self.kind=="odom" and self.payload.stamp_ns!=self.capture_ns:raise ValueError("pose timestamp mismatch")
    @property
    def exposure_key(self):return (self.world_id,self.epoch,self.source,self.kind,self.capture_ns)

@dataclass(frozen=True,slots=True)
class Frame:
    world_id:str
    source:str
    epoch:int
    rgb:Message
    depth:Message
    pose:Pose
    bracket_ns:tuple
    ready_ns:int
    extrapolated:bool=False
    def __post_init__(self):
        if any((m.world_id,m.source,m.epoch)!=(self.world_id,self.source,self.epoch) for m in (self.rgb,self.depth)):
            raise ValueError("mixed identity")
        if self.pose.stamp_ns!=self.rgb.capture_ns:raise ValueError("pose must be at RGB time")
    @property
    def key(self):return (self.world_id,self.epoch,self.source,self.rgb.seq)

@dataclass(frozen=True,slots=True)
class EvalLabels:
    """Only sensor generators/evaluators receive this, never the policy input."""
    target_position:np.ndarray
    segmentation:object=None
