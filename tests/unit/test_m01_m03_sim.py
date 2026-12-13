import numpy as np
import pytest
from scipy.integrate import solve_ivp
from sim_lite.scene import SceneBuilder,World
from sim_lite.target import Route,Target
from sim_lite.dynamics import State,Reference,Plant,integrate
from sim_lite.geometry import Box,Cylinder

def test_seeded_scenes_match_and_are_initially_free():
    builder=SceneBuilder()
    for seed in (4101,4102,4103):
        a,b=builder.build(seed),builder.build(seed)
        assert isinstance(a,World) and a.manifest==b.manifest
        assert not bool(a.occupied(np.array(a.drone_start),.4))
        pts=np.array([a.route.at(s)[0] for s in np.linspace(0,a.route.length,2049)])
        assert not a.occupied(pts,.4).any()

def test_intentional_blocked_case_is_rejected_not_resampled_as_regular():
    result=SceneBuilder().build(4101,pressure=True)
    assert not result["valid"] and result["pressure"]
    assert len(result["rejected_attempts"])==1

def test_arc_target_replay_stop_go_and_no_seam_teleport():
    route=Route();a,b=Target(route),Target(route)
    previous=route.at(0)[0]
    for i in range(1,6001):
        speed=0. if 300<=i<450 else 3.
        x,y=a.step(speed,i*10_000_000),b.step(speed,i*10_000_000)
        np.testing.assert_array_equal(x.position,y.position)
        assert np.linalg.norm(x.position-previous)<.01*a.safe_curve_speed+1e-5
        _,_,curvature=route.at(x.arc_distance)
        assert np.linalg.norm(x.velocity)**2*curvature<=1.5+1e-9
        previous=x.position
    with pytest.raises(ValueError):a.step(1.,a.time_ns)

def test_constant_jerk_matches_independent_ode():
    initial=State(0,np.array([1.,-2.,3.]),np.array([.3,.5,-.2]),np.array([.4,-.6,.1]))
    j=np.array([.7,-.2,.3]);state=initial
    for _ in range(100):state=integrate(state,j,.01)
    def ode(t,s):return np.r_[s[3:6],s[6:9],j]
    truth=solve_ivp(ode,[0,1],np.r_[initial.p,initial.v,initial.a],rtol=1e-12,atol=1e-12).y[:,-1]
    np.testing.assert_allclose(np.r_[state.p,state.v,state.a],truth,atol=1e-11)

def test_speed_violation_is_retained_and_jerk_is_bounded():
    state=State(0,np.zeros(3),np.array([6.1,0,0]),np.array([1.,0,0]))
    result,meta=Plant().step(state,Reference(np.array([20.,0,0])),.01)
    assert np.linalg.norm(meta["jerk"])<=12+1e-12
    assert result.v[0]>6 and "speed_limit_violation" in meta["events"]
    for dt in [0.,-1.,float("nan")]:
        with pytest.raises(ValueError):integrate(state,np.zeros(3),dt)

def test_ray_obstacle_order_and_parallel_cylinder():
    box=Box((5.,-1.,-1.),(6.,1.,1.))
    assert box.intersect(np.zeros(3),np.array([1.,0,0]))==5
    assert np.isinf(box.intersect(np.array([0,2.,0]),np.array([1.,0,0])))
    cylinder=Cylinder((0.,0.),1.,2.,4.)
    assert cylinder.intersect(np.zeros(3),np.array([0.,0,1.]))==2


def test_50hz_command_is_held_across_two_physics_steps():
    plant=Plant();initial=State(0,np.zeros(3),np.zeros(3),np.zeros(3))
    command=plant.command(initial,Reference(np.array([2.,0,0])),.02)
    midpoint,_=plant.advance(initial,command,.01)
    end,_=plant.advance(midpoint,command,.01)
    reference=integrate(initial,command["jerk"],.02)
    np.testing.assert_allclose(np.r_[end.p,end.v,end.a],np.r_[reference.p,reference.v,reference.a],atol=1e-15)
    assert Box((5.,-1.,-1.),(6.,1.,1.)).intersect(np.array([0.,1.,0]),np.array([1.,0,0]))==5
