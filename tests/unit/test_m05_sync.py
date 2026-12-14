import numpy as np
import pytest
from coop.types import Pose,Image,Message
from coop.sync import Synchronizer,SyncConfig

def msg(kind,t,epoch=0,arrival=None,seq=None,p=None,q=None):
    payload=Pose(t,np.zeros(3) if p is None else p,np.array([0,0,0,1]) if q is None else q,np.ones(3)) if kind=="odom" else Image("rgb8" if kind=="rgb" else "16UC1",np.zeros((2,2,3),dtype=np.uint8) if kind=="rgb" else np.ones((2,2),dtype=np.uint16))
    return Message("world","drone_0",epoch,t if seq is None else seq,kind,t,t if arrival is None else arrival,payload)

def test_exact_pair_is_preferred_to_a_later_approximate_depth():
    s=Synchronizer(config=SyncConfig(reset_guard_ns=0))
    for m in [msg("depth",40_000_000),msg("rgb",10_000_000),msg("depth",10_000_000),msg("odom",0,p=[0,0,0]),msg("odom",20_000_000,p=[.02,0,0])]:s.push(m)
    f,=s.drain(80_000_000)
    assert f.rgb.capture_ns==f.depth.capture_ns==10_000_000
    np.testing.assert_allclose(f.pose.position,[.01,0,0])

def test_approximate_wait_and_strict_rejection():
    s=Synchronizer(config=SyncConfig(reset_guard_ns=0,max_wait_ns=50_000_000))
    for m in [msg("rgb",10_000_000),msg("depth",43_000_000),msg("odom",10_000_000)]:s.push(m)
    assert not s.drain(100_000_000,force=True)
    assert s.stats["paired"]==0

def test_out_of_order_duplicate_and_slerp():
    s=Synchronizer(config=SyncConfig(reset_guard_ns=0))
    for m in [msg("odom",20_000_000,q=[0,0,1,0]),msg("rgb",10_000_000),msg("odom",0),msg("depth",10_000_000),msg("rgb",10_000_000)]:s.push(m)
    f,=s.drain(30_000_000)
    np.testing.assert_allclose(abs(f.pose.quaternion_xyzw),[0,0,2**-.5,2**-.5],atol=1e-12)
    assert s.stats["duplicate"]==1
    with pytest.raises(ValueError):f.pose.position[0]=10

def test_reset_rejects_queued_and_inflight_old_epoch_100_times():
    s=Synchronizer(config=SyncConfig(reset_guard_ns=0))
    stale=None
    for epoch in range(101):
        t=(epoch+1)*1_000_000_000
        if epoch:s.reset(epoch,t)
        for m in [msg("rgb",t,epoch),msg("depth",t,epoch),msg("odom",t,epoch)]:s.push(m)
        f,=s.drain(t+1)
        if stale is not None:
            with pytest.raises(ValueError):s.require_current(stale)
        stale=f
        assert not s.push(msg("depth",t-1,epoch-1 if epoch else 1))
        assert f.epoch==s.epoch
    assert s.stats["paired"]==101 and s.stats["wrong_epoch"]==101 and s.stats["resets"]==100

def test_reset_old_header_with_new_epoch_is_rejected():
    s=Synchronizer()
    s.reset(1,1_000_000_000)
    assert not s.push(msg("rgb",999_000_000,1))
    assert s.stats["reset_guard"]==1
    assert not s.drain(2_000_000_000,force=True)

def test_pose_span_jump_and_extrapolation_are_explicit():
    s=Synchronizer(config=SyncConfig(reset_guard_ns=0))
    for m in [msg("odom",0,p=[0,0,0]),msg("odom",20_000_000,p=[10,0,0]),msg("rgb",10_000_000),msg("depth",10_000_000)]:s.push(m)
    assert not s.drain(40_000_000,force=True)
    assert s.stats["pose_unavailable"]==1
    t=Synchronizer(config=SyncConfig(reset_guard_ns=0,max_extrapolation_ns=10_000_000))
    t.push(msg("odom",0))
    assert t.pose_at(10_000_000)[2] is True
    assert t.pose_at(10_000_001) is None

def test_exact_depth_reserved_for_its_matching_rgb():
    s=Synchronizer(config=SyncConfig(reset_guard_ns=0,max_wait_ns=10))
    for m in [msg("rgb",1),msg("rgb",8_000_001),msg("depth",8_000_001),msg("odom",8_000_001)]:s.push(m)
    f,=s.drain(50_000_000,force=True)
    assert f.rgb.capture_ns==f.depth.capture_ns==8_000_001
    assert s.stats["older_unmatched"]==1

def test_bounded_queues_and_clock_regression():
    s=Synchronizer(config=SyncConfig(reset_guard_ns=0,capacity=2,pose_capacity=2))
    for t in range(5):s.push(msg("rgb",t));s.push(msg("odom",t))
    assert len(s.images["rgb"])==len(s.poses)==2
    assert s.stats["image_queue_overflow"]==3 and s.stats["pose_queue_overflow"]==3
