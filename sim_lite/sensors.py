"""FLU camera geometry; depth is forward-axis distance, not slant range."""
from dataclasses import dataclass
import numpy as np
from scipy.spatial.transform import Rotation
from coop.types import Image,Pose,Message,EvalLabels
from .geometry import sphere_intersection

@dataclass(frozen=True)
class Calibration:
    width:int=320
    height:int=192
    fx:float=160.
    fy:float=160.
    cx:float=159.5
    cy:float=95.5
    near:float=.05
    far:float=50.
    mount:tuple=(0.,0.,.1)
    profile:str="network_ideal_pixel_centers"
    def __post_init__(self):
        if min(self.width,self.height,self.fx,self.fy,self.near)<=0 or self.far<=self.near:
            raise ValueError("invalid camera")
    @classmethod
    def release_compatibility(cls):
        f=270/(2*np.tan(np.pi/6))
        return cls(480,270,f,f,239.5,134.5,profile="release_480x270_vertical60")
    def project(self,points,pose):
        p=np.asarray(points,dtype=float)
        R=Rotation.from_quat(pose.quaternion_xyzw).as_matrix()
        c=pose.position+R@self.mount
        local=(p-c)@R
        x=local[...,0]
        with np.errstate(divide="ignore",invalid="ignore"):
            uv=np.stack((self.cx-self.fx*local[...,1]/x,self.cy-self.fy*local[...,2]/x),axis=-1)
        valid=(x>=self.near)&(x<=self.far)
        return uv,x,valid
    def unproject(self,pixels,axis_depth,pose):
        uv=np.asarray(pixels);depth=np.asarray(axis_depth)
        if np.any(depth<=0) or not np.isfinite(depth).all():raise ValueError("invalid depth")
        local=np.stack((np.ones_like(depth),(self.cx-uv[...,0])/self.fx,(self.cy-uv[...,1])/self.fy),axis=-1)*depth[...,None]
        R=Rotation.from_quat(pose.quaternion_xyzw).as_matrix()
        return local@R.T+pose.position+R@self.mount

def linearize_depth(buffer,near,far):
    b=np.asarray(buffer,dtype=float)
    if near<=0 or far<=near or not np.isfinite(b).all() or np.any((b<0)|(b>1)):
        raise ValueError("invalid depth buffer")
    return near*far/(far-(far-near)*b)

class Camera:
    def __init__(self,calibration=None,seed=0,source="drone_0",calib_id="legacy"):
        self.source,self.calib_id=source,calib_id
        self.calibration=calibration or Calibration(width=80,height=48,fx=40,fy=40,cx=39.5,cy=23.5,profile="L0_geometry_only")
        self.rng=np.random.default_rng(seed);self.seq=0
    def capture(self,world,pose,target=None,epoch=0,depth_noise_m=0.):
        k=self.calibration
        u,v=np.meshgrid(np.arange(k.width),np.arange(k.height))
        dc=np.stack((np.ones_like(u),(k.cx-u)/k.fx,(k.cy-v)/k.fy),axis=-1).astype(float)
        R=Rotation.from_quat(pose.quaternion_xyzw).as_matrix()
        origin=pose.position+R@k.mount;directions=dc@R.T
        distance=np.full((k.height,k.width),np.inf);seg=np.full_like(u,-1,dtype=int)
        rgb=np.zeros((k.height,k.width,3),dtype=np.uint8)
        for i,obj in enumerate(world.obstacles):
            hit=obj.intersect(origin,directions);mask=(hit>=k.near)&(hit<distance)
            distance=np.where(mask,hit,distance);seg[mask]=i;rgb[mask]=np.array(obj.color)*255
        if target is not None:
            hit=sphere_intersection(origin,directions,np.asarray(target),.3)
            mask=(hit>=k.near)&(hit<distance)
            distance=np.where(mask,hit,distance);seg[mask]=len(world.obstacles);rgb[mask]=[220,40,40]
        valid=np.isfinite(distance)&(distance<=k.far)
        noisy=np.where(valid,distance+self.rng.normal(0,depth_noise_m,distance.shape),0.)
        mm=np.clip(np.rint(noisy*1000),0,65535).astype(np.uint16)
        rgb_msg=Message(world.manifest["sha256"],self.source,epoch,self.seq,"rgb",pose.stamp_ns,pose.stamp_ns,Image("rgb8",rgb),self.calib_id)
        depth_msg=Message(world.manifest["sha256"],self.source,epoch,self.seq,"depth",pose.stamp_ns,pose.stamp_ns,Image("16UC1",mm),self.calib_id)
        self.seq+=1
        # Segmentation and target truth are deliberately outside the image messages.
        labels=EvalLabels(np.asarray(target) if target is not None else np.zeros(3),
                          {"segmentation":seg,"depth_valid":valid,"axis_depth_m":np.where(valid,distance,0.)})
        return rgb_msg,depth_msg,labels
