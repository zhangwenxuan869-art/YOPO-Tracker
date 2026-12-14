"""M08 stateless no-ROS decoding; the legacy network equivalent center is explicit.
Physical sensor calibration must not silently replace the frozen network K/center.
"""
from dataclasses import dataclass
import numpy as np
from experiments.d0_reaudit.math import decode,observation,preprocess
from .types import Pose,Frame,frozen_array
from types import MappingProxyType

@dataclass(frozen=True)
class Bundle:
    outputs:dict
    world_id:str
    source:str
    epoch:int
    frame_seq:int
    capture_ns:int
    output_kind:str="forward_raw"
    frame_fingerprint:str=""
    calib_id:str="legacy"
    world_epoch:int=0
    def __post_init__(self):
        if self.output_kind!="forward_raw":raise ValueError("inference() already decodes; refuse double decoding")
        expected={"endstate":(1,9,3,5),"target":(1,3,3,5),"cost":(1,3,5),"score":(1,3,5),"time":(1,3,5)}
        result={}
        if set(self.outputs)!=set(expected):raise ValueError("five output keys required")
        for k,shape in expected.items():
            a=np.array(self.outputs[k],copy=True)
            if a.shape!=shape or not np.isfinite(a).all():raise ValueError("bad bundle tensor")
            a.setflags(write=False);result[k]=a
        object.__setattr__(self,"outputs",MappingProxyType(result))
    @classmethod
    def bind(cls,outputs,frame):
        if not isinstance(frame,Frame):raise TypeError("frozen Frame required")
        return cls(outputs,frame.world_id,frame.source,frame.epoch,frame.rgb.seq,frame.rgb.capture_ns,
            frame_fingerprint=frame.fingerprint,calib_id=frame.rgb.calib_id,world_epoch=frame.world_epoch)

@dataclass(frozen=True)
class Proposal:
    world_id:str
    source:str
    epoch:int
    frame_seq:int
    capture_ns:int
    planning_ns:int
    lattice_ids:np.ndarray
    endstate_body:np.ndarray
    endstate_world_pva:np.ndarray
    duration:np.ndarray
    scores:np.ndarray
    costs:np.ndarray
    numeric_valid:np.ndarray
    target_world:np.ndarray
    target_pixel_vud:np.ndarray
    temporal_mode:str
    world_epoch:int=0
    frame_fingerprint:str=""
    calib_id:str="legacy"
    def __post_init__(self):
        for k in ("lattice_ids","endstate_body","endstate_world_pva","duration","scores","costs","numeric_valid","target_world","target_pixel_vud"):
            a=np.array(getattr(self,k),copy=True);a.setflags(write=False);object.__setattr__(self,k,a)

class Adapter:
    NETWORK_K=np.array([[160.,0.,160.],[0.,160.,96.],[0.,0.,1.]])
    NETWORK_CENTER="body-equivalent, original zero translation; not physical camera optical center"
    def decode_all(self,bundle,ego,t0,temporal_mode="capture_aligned"):
        if not isinstance(bundle,Bundle):raise TypeError("Bundle required")
        if temporal_mode=="capture_aligned":
            if not isinstance(ego,Frame):raise TypeError("strict decoding requires source-bound frozen Frame")
            frame=ego
            if (bundle.world_id,bundle.world_epoch,bundle.epoch,bundle.source,bundle.frame_seq)!=frame.key or bundle.capture_ns!=frame.rgb.capture_ns:
                raise ValueError("bundle/frame provenance mismatch")
            if bundle.frame_fingerprint!=frame.fingerprint or bundle.calib_id!=frame.rgb.calib_id:raise ValueError("result/input binding mismatch")
            if t0<frame.ready_ns:raise ValueError("result precedes available input")
            ego=frame.pose.value
        elif not isinstance(ego,Pose):raise TypeError("legacy compatibility requires numeric Pose")
        if temporal_mode not in ("capture_aligned","legacy_recorded_pose"):raise ValueError("unknown temporal mode")
        if int(t0)<max(bundle.capture_ns,ego.stamp_ns):raise ValueError("planning time precedes inputs")
        if temporal_mode=="capture_aligned" and ego.stamp_ns!=bundle.capture_ns:raise ValueError("time/pose not aligned")
        p={"position":ego.position,"quaternion_xyzw":ego.quaternion_xyzw,"velocity":ego.velocity}
        decoded=decode(bundle.outputs,p)
        end=decoded["endstate_body"].reshape(15,3,3).transpose(0,2,1)
        world=decoded["rotation_wc"]@end
        world[:,:,0]+=ego.position
        raw=np.c_[decoded["pixel_uv"][:,1],decoded["pixel_uv"][:,0],decoded["axis_depth"]]
        numeric=(decoded["duration"]>0)&(decoded["duration"]<=10/3+1e-6)
        # Pure numerical validity is not a dynamic/obstacle/safety certificate.
        return Proposal(bundle.world_id,bundle.source,bundle.epoch,bundle.frame_seq,bundle.capture_ns,int(t0),
                        decoded["lattice_id"].copy(),decoded["endstate_body"].copy(),world,
                        decoded["duration"].copy(),decoded["score"].copy(),decoded["cost"].copy(),numeric,
                        decoded["target_world"].T.copy(),raw.copy(),temporal_mode,bundle.world_epoch,bundle.frame_fingerprint,bundle.calib_id)

def endstate_position_to_offsets(points):
    points=np.asarray(points,dtype=float)
    if points.shape!=(15,3) or not np.isfinite(points).all():raise ValueError("15 finite body endpoints required")
    ids=np.arange(14,-1,-1);yaw=np.deg2rad((ids%5-2)*18);pitch=np.deg2rad((ids//5-1)*20)
    actual_yaw=np.arctan2(points[:,1],points[:,0])
    actual_pitch=np.arctan2(points[:,2],np.linalg.norm(points[:,:2],axis=1))
    return np.c_[(actual_yaw-yaw)/(np.pi/12),(actual_pitch-pitch)/(np.pi/12),np.linalg.norm(points,axis=1)/5-1]
