"""Single DIRECT client for D1 calibration probes; no learned control or D2 runs."""
import numpy as np
from scipy.spatial.transform import Rotation
from .sensors import Calibration,linearize_depth

class BulletWorld:
    def __init__(self):
        import pybullet as p
        self.p=p;self.client=p.connect(p.DIRECT)
        if self.client<0:raise RuntimeError("Bullet DIRECT unavailable")
        p.setTimeStep(.01,physicsClientId=self.client)
    def reset(self):
        self.p.resetSimulation(physicsClientId=self.client)
    def close(self):
        if self.client>=0:self.p.disconnect(self.client);self.client=-1
    def box(self,center,half_extents,rotation=None,color=(1,0,0,1)):
        p=self.p;q=[0,0,0,1] if rotation is None else Rotation.from_matrix(rotation).as_quat()
        visual=p.createVisualShape(p.GEOM_BOX,halfExtents=half_extents,rgbaColor=color,physicsClientId=self.client)
        collision=p.createCollisionShape(p.GEOM_BOX,halfExtents=half_extents,physicsClientId=self.client)
        return p.createMultiBody(baseMass=0,baseVisualShapeIndex=visual,baseCollisionShapeIndex=collision,
                                 basePosition=center,baseOrientation=q,physicsClientId=self.client)
    def sphere(self,center,radius=.08,color=(0,1,0,1)):
        p=self.p
        visual=p.createVisualShape(p.GEOM_SPHERE,radius=radius,rgbaColor=color,physicsClientId=self.client)
        return p.createMultiBody(baseMass=0,baseVisualShapeIndex=visual,basePosition=center,physicsClientId=self.client)
    def capture(self,pose,calibration=None):
        k=calibration or Calibration();p=self.p
        R=Rotation.from_quat(pose.quaternion_xyzw).as_matrix();eye=pose.position+R@k.mount
        view=p.computeViewMatrix(eye,eye+R[:,0],R[:,2])
        vfov=float(np.degrees(2*np.arctan(k.height/(2*k.fy))))
        projection=p.computeProjectionMatrixFOV(vfov,k.width/k.height,k.near,k.far)
        _,_,rgba,buffer,seg=p.getCameraImage(k.width,k.height,viewMatrix=view,projectionMatrix=projection,
                                            renderer=p.ER_TINY_RENDERER,physicsClientId=self.client)
        raw=np.asarray(buffer).reshape(k.height,k.width)
        depth=linearize_depth(raw,k.near,k.far)
        ids=np.asarray(seg).reshape(k.height,k.width)
        valid=(raw<1-1e-7)&(ids>=0)
        return {"rgba":np.asarray(rgba).reshape(k.height,k.width,4),"raw_depth_buffer":raw,
                "depth_axis_m":depth,"valid":valid,"evaluation_segmentation":ids,
                "view":np.array(view).reshape(4,4,order="F"),"projection":np.array(projection).reshape(4,4,order="F")}
