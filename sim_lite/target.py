"""Arc-length closed ellipse, with explicit acceleration and curvature limits."""
from dataclasses import dataclass
import numpy as np

class Route:
    def __init__(self,center=(20.,15.,1.2),axes=(8.,5.),samples=16385):
        self.center=np.array(center,dtype=float);self.axes=np.array(axes,dtype=float)
        if np.min(self.axes)<=0 or samples<100:raise ValueError("invalid route")
        self.theta=np.linspace(0,2*np.pi,samples)
        p=np.c_[self.axes[0]*np.cos(self.theta),self.axes[1]*np.sin(self.theta)]
        self.arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]
        self.length=float(self.arc[-1]);self.max_curvature=float(max(self.axes)/min(self.axes)**2)
    def at(self,distance):
        s=float(distance)%self.length
        u=float(np.interp(s,self.arc,self.theta));a,b=self.axes
        p=self.center+np.array([a*np.cos(u),b*np.sin(u),0])
        tangent=np.array([-a*np.sin(u),b*np.cos(u),0]);tangent/=np.linalg.norm(tangent)
        curvature=a*b/(a*a*np.sin(u)**2+b*b*np.cos(u)**2)**1.5
        return p,tangent,float(curvature)

@dataclass(frozen=True)
class TargetTruth:
    time_ns:int
    position:np.ndarray
    velocity:np.ndarray
    acceleration:np.ndarray
    arc_distance:float

class Target:
    def __init__(self,route,max_speed=3.,acceleration=2.,lateral_acceleration=1.5):
        self.route=route;self.max_speed=max_speed;self.max_accel=acceleration;self.lat=lateral_acceleration
        self.speed=0.;self.distance=0.;self.time_ns=0
        self.safe_curve_speed=min(max_speed,np.sqrt(lateral_acceleration/route.max_curvature))
    def step(self,desired_speed,time_ns):
        if time_ns<=self.time_ns or not np.isfinite(desired_speed) or desired_speed<0:
            raise ValueError("non-increasing time or invalid target speed")
        dt=(time_ns-self.time_ns)/1e9
        requested=min(float(desired_speed),self.safe_curve_speed)
        new=self.speed+np.clip(requested-self.speed,-self.max_accel*dt,self.max_accel*dt)
        self.distance+=(self.speed+new)*dt/2
        p,tangent,k=self.route.at(self.distance)
        normal=np.array([-tangent[1],tangent[0],0])
        a=tangent*((new-self.speed)/dt)+normal*k*new*new
        self.speed=new;self.time_ns=int(time_ns)
        return TargetTruth(time_ns,p,tangent*new,a,self.distance)
