"""M01 deterministic geometry; fixed substreams, explicit rejection and manifest."""
from dataclasses import dataclass,asdict
from collections import deque
import hashlib,json,time
import numpy as np
from .geometry import Box,Cylinder
from .target import Route

@dataclass(frozen=True)
class World:
    lower:tuple
    upper:tuple
    obstacles:tuple
    drone_start:tuple
    route:Route
    manifest:dict
    def occupied(self,points,margin=0):
        p=np.asarray(points);out=np.any((p<np.asarray(self.lower)+margin)|(p>np.asarray(self.upper)-margin),axis=-1)
        for obstacle in self.obstacles:out|=obstacle.contains(p,margin)
        return out

class SceneBuilder:
    VERSION="D1-scene-1"
    def build(self,seed,obstacles=12,margin=.4,attempts=12,pressure=False):
        failures=[]
        for attempt in range(attempts):
            children=np.random.SeedSequence([int(seed),attempt]).spawn(4)
            rng=np.random.default_rng(children[0]);route=Route()
            shapes=[Box((4.,4.,0.),(7.,4.4,4.)),Box((6.6,4.4,0.),(7.,7.,4.)),
                    Box((32.,9.,0.),(32.4,13.5,4.)),Box((32.,16.5,0.),(32.4,21.,4.))]
            if pressure:shapes=[Box((0,0,0),(40,30,6))]
            for i in range(obstacles):
                x,y=rng.uniform([2,2],[38,28]);height=float(rng.uniform(2,5))
                if i%2:shapes.append(Cylinder((float(x),float(y)),float(rng.uniform(.2,.6)),0,height))
                else:
                    w=rng.uniform(.3,1.,2)
                    shapes.append(Box((float(x-w[0]),float(y-w[1]),0),(float(x+w[0]),float(y+w[1]),height)))
            initial=(10.,15.,2.)
            manifest={"version":self.VERSION,"seed":int(seed),"attempt":attempt,"bounds":[[0,0,0],[40,30,6]],
                      "random_substreams":[s.spawn_key for s in children],"drone_start":initial,
                      "route":{"type":"closed_arc_length_ellipse","center":route.center.tolist(),"axes":route.axes.tolist(),
                               "length":route.length,"maximum_curvature":route.max_curvature},
                      "obstacles":[{"type":type(o).__name__,**asdict(o)} for o in shapes],
                      "fault_schedule":[{"time_ns":1_000_000_000,"kind":"late_depth","delay_ns":80_000_000},
                                        {"time_ns":2_000_000_000,"kind":"reset"}],"pressure":pressure}
            world=World((0.,0.,0.),(40.,30.,6.),tuple(shapes),initial,route,manifest)
            points=np.array([route.at(s)[0] for s in np.linspace(0,route.length,2049)])
            reason=None
            if bool(world.occupied(np.array(initial),margin)):reason="initial_collision"
            elif world.occupied(points,margin).any():reason="target_route_intersects_inflated_obstacle"
            elif not self.connected(world,initial,route.at(0)[0],margin):reason="disconnected"
            if reason:
                failures.append({"attempt":attempt,"reason":reason})
                if pressure:break
                continue
            manifest["rejected_attempts"]=failures
            encoded=json.dumps(manifest,sort_keys=True,separators=(",",":")).encode()
            manifest["sha256"]=hashlib.sha256(encoded).hexdigest()
            manifest["valid"]=True
            return world
        return {"valid":False,"seed":int(seed),"pressure":pressure,"rejected_attempts":failures}

    def connected(self,world,start,goal,margin,resolution=.5):
        xs=np.arange(.25,40,.5);ys=np.arange(.25,30,.5)
        xx,yy=np.meshgrid(xs,ys,indexing="ij")
        points=np.stack((xx,yy,np.full_like(xx,start[2])),axis=-1)
        blocked=world.occupied(points,margin)
        idx=lambda p:(int(np.clip(p[0]/resolution,0,len(xs)-1)),int(np.clip(p[1]/resolution,0,len(ys)-1)))
        source,target=idx(start),idx(goal)
        if blocked[source] or blocked[target]:return False
        queue=deque([source]);seen={source}
        while queue:
            a,b=queue.popleft()
            if (a,b)==target:return True
            for x,y in ((a-1,b),(a+1,b),(a,b-1),(a,b+1)):
                if 0<=x<len(xs) and 0<=y<len(ys) and not blocked[x,y] and (x,y) not in seen:
                    seen.add((x,y));queue.append((x,y))
        return False
