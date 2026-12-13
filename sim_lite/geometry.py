from dataclasses import dataclass
import numpy as np

@dataclass(frozen=True)
class Box:
    lower:tuple
    upper:tuple
    color:tuple=(.5,.5,.5)
    def contains(self,points,margin=0):
        p=np.asarray(points)
        return np.all((p>=np.asarray(self.lower)-margin)&(p<=np.asarray(self.upper)+margin),axis=-1)
    def intersect(self,origin,directions):
        origin=np.asarray(origin);d=np.asarray(directions)
        nonparallel=abs(d)>1e-15
        a=np.divide(np.array(self.lower)-origin,d,out=np.full_like(d,-np.inf,dtype=float),where=nonparallel)
        b=np.divide(np.array(self.upper)-origin,d,out=np.full_like(d,np.inf,dtype=float),where=nonparallel)
        lo=np.maximum.reduce(np.minimum(a,b),axis=-1);hi=np.minimum.reduce(np.maximum(a,b),axis=-1)
        parallel=abs(d)<1e-15
        outside=np.any(parallel&((origin<self.lower)|(origin>self.upper)),axis=-1)
        t=np.where(lo>=0,lo,hi)
        return np.where((hi>=np.maximum(lo,0))&~outside,t,np.inf)

@dataclass(frozen=True)
class Cylinder:
    center:tuple
    radius:float
    z_min:float
    z_max:float
    color:tuple=(.4,.6,.3)
    def contains(self,points,margin=0):
        p=np.asarray(points)
        return ((np.sum((p[...,:2]-self.center)**2,axis=-1)<=(self.radius+margin)**2)&
                (p[...,2]>=self.z_min-margin)&(p[...,2]<=self.z_max+margin))
    def intersect(self,origin,directions):
        o=np.asarray(origin,dtype=float);d=np.asarray(directions,dtype=float);x=o[:2]-self.center
        A=np.sum(d[...,:2]**2,axis=-1);B=2*np.sum(d[...,:2]*x,axis=-1);C=np.dot(x,x)-self.radius**2
        disc=B*B-4*A*C;root=np.sqrt(np.maximum(disc,0))
        out=np.full(d.shape[:-1],np.inf)
        for sign in (-1,1):
            t=np.divide(-B+sign*root,2*A,out=np.full_like(A,np.inf),where=A>1e-15)
            z=o[2]+t*d[...,2]
            good=(disc>=0)&(t>=0)&(z>=self.z_min)&(z<=self.z_max)
            out=np.minimum(out,np.where(good,t,np.inf))
        for z in (self.z_min,self.z_max):
            t=np.divide(z-o[2],d[...,2],out=np.full(d.shape[:-1],np.inf),where=abs(d[...,2])>1e-15)
            xy=o[:2]+t[...,None]*d[...,:2]
            good=(t>=0)&(np.sum((xy-self.center)**2,axis=-1)<=self.radius**2)
            out=np.minimum(out,np.where(good,t,np.inf))
        return out

def sphere_intersection(origin,directions,center,radius):
    x=np.asarray(origin)-center;d=np.asarray(directions);A=np.sum(d*d,axis=-1)
    B=2*np.sum(d*x,axis=-1);C=np.dot(x,x)-radius**2
    disc=B*B-4*A*C
    t=(-B-np.sqrt(np.maximum(disc,0)))/(2*A)
    return np.where((disc>=0)&(t>=0),t,np.inf)
