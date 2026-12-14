import dataclasses
import numpy as np
import pytest
from coop.types import Pose,Image,Message,Frame
from coop.sync import Synchronizer,SyncConfig
from coop.adapter import Bundle,Adapter
MS=1_000_000

def message(kind,t,arrival,seq,source="drone_0",world="world",epoch=0,offset=0):
    value=Pose(t,[offset,0,2],[0,0,0,1],[0,0,0]) if kind=="odom" else Image("rgb8" if kind=="rgb" else "16UC1",np.ones((2,2,3),dtype="u1") if kind=="rgb" else np.ones((2,2),dtype="u2"))
    return Message(world,source,epoch,seq,kind,t,arrival,value)

def sequence(skew):
    messages=[]
    for i in range(60):
        t=(1000+50*i)*MS;shift=(5 if i%2==0 else 0) if skew=="mixed" else skew
        messages.extend([message("rgb",t,t+4*MS,i),message("depth",t+shift*MS,t+8*MS,i)])
    for i in range(172):
        t=(1000+20*i)*MS;messages.append(message("odom",t,t+2*MS,i))
    return sorted(messages,key=lambda m:m.arrival_ns)

@pytest.mark.parametrize("skew",[0,5,-5,10,-10,"mixed",11,-11])
def test_bounded_approximate_pairing_has_full_denominator(skew):
    s=Synchronizer();frames=[]
    for m in sequence(skew):s.push(m);frames.extend(s.drain(m.arrival_ns))
    assert len(frames)==(0 if skew in [11,-11] else 60)
    assert all(f.ready_ns-f.rgb.capture_ns<=30*MS for f in frames)
    assert all(max(f.rgb.arrival_ns,f.depth.arrival_ns)<=f.ready_ns for f in frames)
    assert all(v["balanced"] for v in s.accounting().values())

def single(source="drone_0",world="world",offset=0,seq=0):
    s=Synchronizer(world,source)
    for k in ["rgb","depth","odom"]:s.push(message(k,1000*MS,1005*MS,seq,source,world,offset=offset))
    return s,s.drain(1006*MS)[0]

def outputs():
    out={"endstate":np.zeros((1,9,3,5),"f4"),"target":np.ones((1,3,3,5),"f4")*.5,
        "cost":np.ones((1,3,5),"f4"),"score":np.ones((1,3,5),"f4")*.95,"time":np.ones((1,3,5),"f4")*.5}
    out["target"][:,2]=5;return out

def test_foreign_world_source_pose_and_result_are_rejected():
    sync,f=single();_,foreign=single("drone_1",offset=10);_,world=single(world="other")
    for wrong in [foreign,world]:
        with pytest.raises(ValueError):sync.require_current(wrong)
        with pytest.raises(ValueError):Adapter().decode_all(Bundle.bind(outputs(),f),wrong,wrong.ready_ns)
        with pytest.raises(ValueError):dataclasses.replace(f,pose=wrong.pose)
    with pytest.raises(TypeError):Adapter().decode_all(Bundle.bind(outputs(),f),foreign.pose.value,f.ready_ns)
    result=Adapter().decode_all(Bundle.bind(outputs(),f),f,f.ready_ns)
    assert result.source=="drone_0"

def test_premature_and_stale_inputs_and_sequence_reuse():
    s=Synchronizer()
    for k in ["rgb","depth","odom"]:s.push(message(k,1000*MS,1035*MS,1))
    assert not s.drain(1010*MS)
    f,=s.drain(1036*MS)
    with pytest.raises(ValueError):s.require_current(f,1076*MS)
    for k in ["rgb","depth","odom"]:assert not s.push(message(k,1050*MS,1058*MS,1))
    assert s.stats["sequence_conflict"]==3
    delayed=Synchronizer()
    for k in ["rgb","depth","odom"]:assert not delayed.push(message(k,1000*MS,1300*MS,0))
    assert not delayed.drain(1300*MS) and delayed.stats["stale_on_arrival"]==3
    assert all(x["balanced"] for x in delayed.accounting().values())

def test_metadata_and_events_are_bounded_without_odom():
    s=Synchronizer(config=SyncConfig(capacity=2,metadata_capacity=128,event_capacity=64))
    for i in range(2000):
        t=(1000+50*i)*MS
        for k in ["rgb","depth"]:s.push(message(k,t,t+6*MS,i))
        s.drain(t+6*MS)
    assert len(s.seen)<=128 and len(s.sequences)<=128 and len(s.events)<=64
    assert s.stats["diagnostic_events_total"]>1000
    assert all(x["balanced"] for x in s.accounting().values())

def test_completed_old_result_and_duplicate_consumption_after_reset():
    s,f=single();b=Bundle.bind(outputs(),f)
    s.require_current(f,f.ready_ns,consume=True)
    with pytest.raises(ValueError):s.require_current(f,f.ready_ns,consume=True)
    s.reset(1,1100*MS)
    with pytest.raises(ValueError):s.require_current(f,1101*MS)
    assert s.stats["resets"]==1
    _,other=single(seq=1)
    with pytest.raises(ValueError):Adapter().decode_all(b,other,other.ready_ns)


def test_inflight_result_binding_deadline_and_single_agent_reset():
    from coop.freeze import InputGate
    s,f=single();gate=InputGate(s)
    gate.freeze(f,f.ready_ns,0,1030*MS,1040*MS)
    with pytest.raises(ValueError):gate.complete(f.key,'wrong',1010*MS)
    s,f=single();gate=InputGate(s);gate.freeze(f,f.ready_ns,0,1030*MS,1040*MS)
    with pytest.raises(ValueError):gate.complete(f.key,f.fingerprint,1031*MS)
    s,f=single();gate=InputGate(s);gate.freeze(f,f.ready_ns,0,1030*MS,1040*MS);gate.reset(1,1100*MS)
    with pytest.raises(ValueError):gate.complete(f.key,f.fingerprint,1110*MS)
    s,f=single();gate=InputGate(s);gate.freeze(f,f.ready_ns,0,1030*MS,1040*MS)
    ticket,frame=gate.complete(f.key,f.fingerprint,1015*MS)
    assert ticket.key==frame.key and gate.stats['accepted']==1
    with pytest.raises(ValueError):gate.complete(f.key,f.fingerprint,1016*MS)


def test_world_reset_and_local_generation_are_distinct():
    from dataclasses import replace
    a,fa=single();b,fb=single("drone_1")
    b.reset(1,1100*MS)
    assert a.require_current(fa) is fa
    with pytest.raises(ValueError):b.require_current(fb)
    a.reset(1,1200*MS,world_epoch=1);b.reset(2,1200*MS,world_epoch=1)
    assert a.world_epoch==b.world_epoch==1 and a.epoch!=b.epoch
    assert not a.push(replace(message("rgb",1500*MS,1505*MS,2,epoch=1),world_epoch=0))
    assert a.push(replace(message("rgb",1500*MS,1505*MS,2,epoch=1),world_epoch=1))


def test_spoofed_or_duplicate_response_cannot_release_an_owned_slot():
    from coop.freeze import Ticket,claim_result_slot
    ticket=Ticket(('w',0,0,'drone_0',2),'fp',0,1,2,30,40)
    context=(ticket,None,None,None,None,0,0.,'digest');pending={ticket.key:context};busy={0,1}
    good={'key':ticket.key,'slot':0,'fingerprint':'fp','input_digest':'digest'}
    for changes in [{'key':('foreign',0,0,'drone_1',2)},{'slot':1},{'fingerprint':'bad'},{'input_digest':'bad'}]:
        with pytest.raises((ValueError,LookupError)):claim_result_slot(pending,busy,dict(good,**changes))
        assert busy=={0,1} and pending[ticket.key] is context
    assert claim_result_slot(pending,busy,good) is context and busy=={1}
    with pytest.raises(LookupError):claim_result_slot(pending,busy,good)
    assert busy=={1}


def test_rejected_candidate_restores_polynomial_not_only_its_clock():
    import types,copy
    from experiments.d2.legacy_state import snapshot,restore
    node=types.SimpleNamespace(ctrl_time=.3,target=np.array([1.,2.,3.]),EKF=types.SimpleNamespace(x=np.zeros(6)),optimal_poly_x=types.SimpleNamespace(coeff=np.array([1.,2.,3.])),optimal_poly_y=None,optimal_poly_z=None)
    saved=snapshot(node);original=np.polyval(node.optimal_poly_x.coeff,[0,.5,1])
    node.ctrl_time=0.;node.target[:]=100;node.EKF.x[:]=4;node.optimal_poly_x=types.SimpleNamespace(coeff=np.array([99.,99.,99.]))
    restore(node,saved)
    np.testing.assert_array_equal(np.polyval(node.optimal_poly_x.coeff,[0,.5,1]),original)
    np.testing.assert_array_equal(node.target,[1.,2.,3.]);assert node.ctrl_time==.3


def test_native_search_brake_handoff_preserves_reference_and_original_mode():
    from types import SimpleNamespace
    from coop.control import native_search_hold
    def msg():return SimpleNamespace(trajectory_flag=1,TRAJECTORY_STATUS_EMPTY=0,position=[1,2,3],velocity=[0,0,0],acceleration=[0,0,0])
    node=SimpleNamespace(searching=True,ctrl_time=.5,traj_time=1.)
    a=msg();native_search_hold(node,a,True);assert a.trajectory_flag==1
    node.ctrl_time=1.;a=msg();report=native_search_hold(node,a,True)
    assert a.trajectory_flag==0 and a.position==[1,2,3] and report['reason'] is not None
    a=msg();native_search_hold(node,a,False);assert a.trajectory_flag==1
    node.searching=False;a=msg();native_search_hold(node,a,True);assert a.trajectory_flag==1


def test_future_activation_keeps_old_control_until_t0_and_starts_at_zero():
    from types import SimpleNamespace
    from experiments.d2.legacy_state import snapshot,restore
    from experiments.d2.activation import activate_candidate
    n=SimpleNamespace(ctrl_time=.2,ctrl_dt=.02,desire_pos=np.array([1.,0,2]),desire_vel=np.zeros(3),desire_acc=np.zeros(3),optimal_poly_x='old',optimal_poly_y='old',optimal_poly_z='old',last_yaw=.1,odom='current',searching=False,search_yaw_dot=0.,EKF=SimpleNamespace(x=np.zeros(6)))
    before=snapshot(n);n.optimal_poly_x='new';n.ctrl_time=0.;candidate=snapshot(n)
    restore(n,before);n.ctrl_time+=.02;n.last_yaw=.2;n.odom='latest'
    assert n.optimal_poly_x=='old' and n.ctrl_time==.22
    activate_candidate(n,candidate,True)
    assert n.ctrl_time==-.02 and n.optimal_poly_x=='new' and n.last_yaw==.2 and n.odom=='latest'
    n.ctrl_time+=n.ctrl_dt;assert n.ctrl_time==0.


def test_fresh_freeze_and_derived_result_ttl_are_distinct():
    from coop.freeze import InputGate
    s,f=single();gate=InputGate(s)
    gate.freeze(f,1010*MS,0,1090*MS,1100*MS)
    ticket,result=gate.complete(f.key,f.fingerprint,1080*MS)
    assert result is f  # original exposure is still stamped1000ms, not fresh coverage at1080
    with pytest.raises(ValueError):s.require_current(f,1080*MS)
    s,f=single();gate=InputGate(s)
    with pytest.raises(ValueError):gate.freeze(f,1080*MS,0,1090*MS,1100*MS)
