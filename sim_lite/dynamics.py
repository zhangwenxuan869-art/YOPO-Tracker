"""M03: bounded-jerk integration; violations are events, never state clipping."""
from dataclasses import dataclass,field
import numpy as np
from coop.types import frozen_array

def project_norm(x,bound):
    x=np.asarray(x,dtype=float)
    if not np.isfinite(x).all() or bound<=0:raise ValueError("invalid norm projection")
    return x*min(1.,bound/max(float(np.linalg.norm(x)),1e-15))

@dataclass(frozen=True)
class State:
    time_ns:int
    p:np.ndarray
    v:np.ndarray
    a:np.ndarray
    yaw:float=0.
    yaw_rate:float=0.
    def __post_init__(self):
        for key in ("p","v","a"):object.__setattr__(self,key,frozen_array(getattr(self,key),(3,)))
        if not np.isfinite([self.yaw,self.yaw_rate]).all():raise ValueError("nonfinite yaw")

@dataclass(frozen=True)
class Reference:
    p:np.ndarray
    v:np.ndarray=field(default_factory=lambda:np.zeros(3))
    a:np.ndarray=field(default_factory=lambda:np.zeros(3))
    yaw:float=0.

def integrate(state,jerk,dt):
    j=np.asarray(jerk,dtype=float)
    if not np.isfinite(dt) or dt<=0 or j.shape!=(3,) or not np.isfinite(j).all():raise ValueError("invalid integration")
    return State(state.time_ns+round(dt*1e9),state.p+state.v*dt+state.a*dt**2/2+j*dt**3/6,
                 state.v+state.a*dt+j*dt**2/2,state.a+j*dt,state.yaw,state.yaw_rate)

class Plant:
    def __init__(self,vmax=6.,amax=6.,jmax=12.,kp=4.,kv=3.,yaw_rate=1.,yaw_acc=3.):
        self.vmax,self.amax,self.jmax=vmax,amax,jmax
        self.kp,self.kv,self.max_yaw_rate,self.max_yaw_acc=kp,kv,yaw_rate,yaw_acc
    def command(self,state,reference,dt):
        if dt<=0 or not np.isfinite(np.r_[reference.p,reference.v,reference.a,reference.yaw]).all():raise ValueError("invalid reference")
        wanted=project_norm(reference.a+self.kp*(reference.p-state.p)+self.kv*(reference.v-state.v),self.amax)
        j=project_norm((wanted-state.a)/dt,self.jmax)
        if np.linalg.norm(state.v+state.a*dt+j*dt*dt/2)>self.vmax:
            brake=project_norm(-state.v,self.amax)
            j=project_norm((brake-state.a)/dt,self.jmax)
        yaw_error=(reference.yaw-state.yaw+np.pi)%(2*np.pi)-np.pi
        desired=np.clip(yaw_error/dt,-self.max_yaw_rate,self.max_yaw_rate)
        yaw_acc=float(np.clip((desired-state.yaw_rate)/dt,-self.max_yaw_acc,self.max_yaw_acc))
        return {"jerk":j,"yaw_acceleration":yaw_acc}
    def advance(self,state,command,dt):
        result=integrate(state,command["jerk"],dt)
        rate=state.yaw_rate+command["yaw_acceleration"]*dt
        yaw=(state.yaw+(state.yaw_rate+rate)*dt/2+np.pi)%(2*np.pi)-np.pi
        result=State(result.time_ns,result.p,result.v,result.a,float(yaw),float(rate))
        events=[]
        if np.linalg.norm(result.v)>self.vmax+1e-10:events.append("speed_limit_violation")
        if np.linalg.norm(result.a)>self.amax+1e-10:events.append("acceleration_limit_violation")
        return result,{"jerk":command["jerk"],"events":events}
    def step(self,state,reference,dt):
        return self.advance(state,self.command(state,reference,dt),dt)
