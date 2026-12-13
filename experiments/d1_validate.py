"""D1 reproducible scene, dynamics, sensors, camera calibration and all-grid regression."""
import argparse,json,csv,time,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from experiments.baseline_probe import write_json,sha256
from experiments.d0_reaudit.cdr import odometry
from experiments.d0_reaudit.full import summary
from coop.types import Pose,Message
from coop.sync import Synchronizer,SyncConfig
from coop.adapter import Bundle,Adapter
from sim_lite.scene import SceneBuilder,World
from sim_lite.target import Target
from sim_lite.dynamics import State,Plant,Reference
from sim_lite.sensors import Camera,Calibration
from sim_lite.bullet_world import BulletWorld

def legacy_regression(runtime,out):
    max_error={"endstate":0.,"target":0.,"duration":0.};flips=0;count=0;timings=[]
    adapter=Adapter()
    for name in ("official_take01","official_respawn","official_sweep"):
        root=runtime/name
        ev=[json.loads(s) for s in (root/"events.jsonl").read_text().splitlines()]
        starts={e["frame"]:e for e in ev if e["kind"]=="frame_start"}
        for e in (e for e in ev if e["kind"]=="frame_complete" and e["has_policy"]):
            with np.load(root/e["file"],allow_pickle=False) as a:
                p=odometry(a["ros_odom"].tobytes());start=starts[e["frame"]]
                capture=start["rgb_stamp"]["sec"]*10**9+start["rgb_stamp"]["nanosec"]
                bundle=Bundle({k:a["output_"+k] for k in ("endstate","target","cost","score","time")},
                              name,"drone_0",e["epoch"],e["frame"],capture)
                pose=Pose(p["stamp_ns"],p["position"],p["quaternion_xyzw"],p["velocity"])
                tick=max(capture,p["stamp_ns"],start["clock_ns"])
                t=time.perf_counter_ns()
                proposal=adapter.decode_all(bundle,pose,tick,temporal_mode="legacy_recorded_pose")
                timings.append((time.perf_counter_ns()-t)/1e6)
                for key,x,y in (("endstate",proposal.endstate_body,a["decoded_endstate"]),
                                 ("target",proposal.target_world,a["nms_target_world"].T),
                                 ("duration",proposal.duration,a["decoded_duration"])):
                    max_error[key]=max(max_error[key],float(np.max(abs(x-y))))
                    if not np.allclose(x,y,atol=1e-5,rtol=1e-4):raise ValueError("M08 grid differs "+key)
                if not np.array_equal(proposal.scores,a["nms_score"]) or not np.array_equal(proposal.costs,a["nms_cost"]):
                    raise ValueError("raw score/cost not preserved")
                if not np.array_equal(proposal.lattice_ids,np.arange(14,-1,-1)):raise ValueError("lattice order")
                count+=1
    result={"frames":count,"grids":count*15,"max_abs":max_error,"decode_ms":summary(timings),
            "mode":"legacy recorded pose; sensor alignment not asserted for old E0",
            "EKF_called":False,"truth_input":False}
    if count!=3299 or result["decode_ms"]["p95"]>=5:raise ValueError("M08 scope/latency gate")
    write_json(out/"legacy_all_grid.json",result);return result

def l0_scene(seed,out):
    t=time.perf_counter();world=SceneBuilder().build(seed)
    if not isinstance(world,World):raise ValueError("regular scene failed "+str(world))
    write_json(out/f"scene_{seed}.json",world.manifest)
    camera=Camera(seed=np.random.SeedSequence([seed,17]));target=Target(world.route)
    state=State(0,np.array(world.drone_start),np.zeros(3),np.zeros(3));plant=Plant()
    ref=Reference(state.p.copy());held=None;control_updates=0;records=[];messages=[];step_times=[];image_hashes=[]
    for step in range(1,1201):
        now=step*10_000_000;start=time.perf_counter_ns()
        if step%2==1:
            held=plant.command(state,ref,.02);control_updates+=1
        state,meta=plant.advance(state,held,.01);step_times.append((time.perf_counter_ns()-start)/1e6)
        speed=0. if 4_000_000_000<=now<5_000_000_000 else 2.
        truth=target.step(speed,now)
        q=Rotation.from_euler("z",state.yaw).as_quat()
        pose=Pose(now,state.p,q,state.v)
        if step%2==0:
            messages.append(Message(world.manifest["sha256"],"drone_0",0,step,"odom",now,now+2_000_000,pose))
        if step%5==0:
            rgb,depth,labels=camera.capture(world,pose,truth.position)
            # Labels are kept on the evaluator side; Message payloads never carry them.
            from dataclasses import replace
            messages.extend([replace(rgb,arrival_ns=now+4_000_000),replace(depth,arrival_ns=now+8_000_000)])
            image_hashes.append(__import__("hashlib").sha256(rgb.payload.pixels.tobytes()+depth.payload.pixels.tobytes()).hexdigest())
            if step in (5,600,1200):
                import matplotlib.pyplot as plt
                plt.imsave(out/f"l0_{seed}_{step:04d}.png",rgb.payload.pixels)
        records.append({"time_ns":now,"drone_x":state.p[0],"drone_y":state.p[1],"drone_z":state.p[2],
                        "target_x":truth.position[0],"target_y":truth.position[1],"target_z":truth.position[2],
                        "target_speed":np.linalg.norm(truth.velocity),"target_accel":np.linalg.norm(truth.acceleration),
                        "jerk":np.linalg.norm(meta["jerk"]),"dynamic_events":"|".join(meta["events"])})
    s=Synchronizer(world.manifest["sha256"],config=SyncConfig(reset_guard_ns=0))
    frames=[]
    for m in sorted(messages,key=lambda x:(x.arrival_ns,x.seq,x.kind)):
        s.push(m);frames.extend(s.drain(m.arrival_ns))
    frames.extend(s.drain(messages[-1].arrival_ns+1_000_000_000,force=True))
    if len(frames)!=240 or any(f.rgb.capture_ns!=f.depth.capture_ns for f in frames):raise ValueError("L0 synchronization")
    with (out/f"l0_{seed}.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(records[0]));w.writeheader();w.writerows(records)
    if max(step_times)>=10:raise ValueError("M03 single-step budget exceeded")
    return {"seed":seed,"manifest":world.manifest["sha256"],"physics_steps":len(records),"control_updates":control_updates,"camera_frames":len(frames),
            "fixed_rates":{"physics_hz":100,"control_hz":50,"camera_hz":20,"planning_grid_hz":10},
            "plant_step_ms":summary(step_times),"sensor_image_hashes":image_hashes,
            "seconds_to_generate":time.perf_counter()-t,"labels_to_planner":False,
            "interpretation":"L0 geometric sensor/dynamics fixture, no YOPO policy or task success measurement"}

def calibration(out):
    import matplotlib.pyplot as plt
    rows=[];marker_rows=[];world=BulletWorld()
    try:
        for group,k in (("ideal_network",Calibration()),("release_compat",Calibration.release_compatibility())):
            for distance in (2.,5.,10.):
                for angles in ((0,0,0),(.4,.15,.3)):
                    world.reset();pose=Pose(0,[1,2,3],Rotation.from_euler("ZYX",angles).as_quat(),[0,0,0])
                    R=Rotation.from_quat(pose.quaternion_xyzw).as_matrix();c=pose.position+R@k.mount
                    world.box(c+R@np.array([distance+.01,0,0]),[.01,30,30],R)
                    start=time.perf_counter_ns();image=world.capture(pose,k);render_ms=(time.perf_counter_ns()-start)/1e6
                    error=float(np.max(abs(image["depth_axis_m"]-distance)))
                    if error>=.01:raise ValueError("plane metric depth")
                    local=np.array([[distance,0,0],[distance,.3,-.2]])
                    points=local@R.T+c;uv,axis,valid=k.project(points,pose)
                    clip=(image["projection"]@image["view"]@np.c_[points,np.ones(len(points))].T).T
                    ndc=clip[:,:3]/clip[:,3,None]
                    reference=np.c_[(ndc[:,0]+1)*k.width/2-.5,(1-ndc[:,1])*k.height/2-.5]
                    pixel_error=float(np.max(abs(reference-uv)))
                    if pixel_error>=.5:raise ValueError("independent projection")
                    rows.append({"profile":group,"distance_m":distance,"angles":angles,"projection_max_px":pixel_error,
                                 "plane_max_depth_error_m":error,"render_ms":render_ms})
                    if angles==(0,0,0):
                        plt.imsave(out/f"bullet_{group}_{int(distance)}m.png",image["rgba"])
            world.reset();pose=Pose(0,[0,0,2],[0,0,0,1],[0,0,0])
            points=[np.array([d,y,2.3]) for d,y in [(2,.2),(5,.5),(10,-1.)]]
            for point in points:
                world.reset();uid=world.sphere(point,.15)
                im=world.capture(pose,k);ys,xs=np.where((im["evaluation_segmentation"]&0xffffff)==uid)
                expected,_,_=k.project(point,pose)
                error=float(np.linalg.norm(np.array([xs.mean(),ys.mean()])-expected))
                if error>1:raise ValueError("raster projection")
                marker_rows.append({"profile":group,"point":point.tolist(),"raster_error_px":error})
    finally:world.close()
    result={"backend":"PyBullet DIRECT TinyRenderer","plane_probes":rows,"marker_probes":marker_rows,
            "pixel_convention":"index centers (W-1)/2; original network uses edge-like W/2, explicitly separate",
            "depth":"OpenGL buffer converted to camera forward-axis meters; background invalid",
            "network_geometry":"legacy equivalent K=160 and zero translation remain unchanged for M08",
            "L1b_enabled":False,"multi_agent_closed_loop":False}
    write_json(out/"camera_calibration.json",result);return result

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("--old-runtime",required=True);p.add_argument("--out",required=True)
    a=p.parse_args(argv);out=Path(a.out);out.mkdir(parents=True,exist_ok=False)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    scenes=[l0_scene(seed,out) for seed in (4101,4102,4103)]
    pressure=SceneBuilder().build(4101,pressure=True)
    assert not pressure["valid"];write_json(out/"pressure_scene.json",pressure)
    cameras=calibration(out);legacy=legacy_regression(Path(a.old_runtime),out)
    fig,ax=plt.subplots(figsize=(7,5),layout="constrained")
    world=SceneBuilder().build(4101)
    for obstacle in world.obstacles:
        from sim_lite.geometry import Box
        if isinstance(obstacle,Box):
            lo,hi=np.array(obstacle.lower),np.array(obstacle.upper)
            ax.add_patch(plt.Rectangle(lo[:2],*(hi-lo)[:2],color="grey",alpha=.5))
        else:ax.add_patch(plt.Circle(obstacle.center,obstacle.radius,color="grey",alpha=.5))
    points=np.array([world.route.at(s)[0] for s in np.linspace(0,world.route.length,1000)])
    ax.plot(points[:,0],points[:,1],label="target reference route")
    ax.scatter(*world.drone_start[:2],label="drone initial",marker="^")
    ax.set(xlim=(0,40),ylim=(0,30),xlabel="World X (m)",ylabel="World Y (m)",title="D1 deterministic L0 geometry (seed 4101)")
    ax.set_aspect("equal");ax.legend();fig.savefig(out/"scene_manifest.png",dpi=160);plt.close(fig)
    result={"stage":"D1","status":"PASS","scenes":scenes,"camera_probes":len(cameras["plane_probes"]),
            "legacy_all_grid":legacy,"D2_started":False,"conditional_L1b_not_required":True}
    write_json(out/"summary.json",result)
    print(json.dumps({k:v for k,v in result.items() if k!="scenes"},indent=2))
    return 0
if __name__=="__main__":raise SystemExit(main())
