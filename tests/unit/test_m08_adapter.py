import sys
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from coop.types import Pose,EvalLabels
from coop.adapter import Bundle,Adapter,endstate_position_to_offsets

def bundle():
    out={"endstate":np.zeros((1,9,3,5),np.float32),"target":np.ones((1,3,3,5),np.float32)*.5,
         "cost":np.ones((1,3,5),np.float32),"score":np.ones((1,3,5),np.float32)*.5,"time":np.ones((1,3,5),np.float32)*.5}
    out["target"][:,2]=5
    return Bundle(out,"test","drone_0",0,3,1_000_000)

def test_all_grid_order_duration_roundtrip_and_independence():
    b=bundle();e=Pose(b.capture_ns,np.zeros(3),[0,0,0,1],np.zeros(3))
    a=Adapter().decode_all(b,e,b.capture_ns,temporal_mode="legacy_recorded_pose")
    assert list(a.lattice_ids)==list(range(14,-1,-1))
    np.testing.assert_allclose(a.endstate_body[7,:3],[5,0,0],atol=1e-6)
    np.testing.assert_allclose(a.duration,5/3,atol=1e-7)
    np.testing.assert_allclose(endstate_position_to_offsets(a.endstate_body[:,:3]),0,atol=3e-7)
    assert a.endstate_world_pva.shape==(15,3,3)
    with pytest.raises(TypeError):Adapter().decode_all(b,e,b.capture_ns,truth=EvalLabels(np.zeros(3)))
    assert "rclpy" not in sys.modules

def test_known_yaw_pixel_and_units_t02():
    b=bundle();out={k:v.copy() for k,v in b.outputs.items()}
    out["target"][0,0,1,2]=.75;out["target"][0,1,1,2]=0
    b=Bundle(out,"test","drone_0",0,0,0)
    e=Pose(0,[10,-2,3],Rotation.from_euler("z",90,degrees=True).as_quat(),[0,0,0])
    p=Adapter().decode_all(b,e,0,temporal_mode="legacy_recorded_pose")
    np.testing.assert_allclose(p.target_world[7],[9,3,2.5],atol=1e-6)

def test_bad_shape_duration_double_decode_and_time_are_rejected():
    b=bundle();e=Pose(b.capture_ns,np.zeros(3),[0,0,0,1],np.zeros(3))
    with pytest.raises(ValueError):Bundle(b.outputs,"x","y",0,0,0,output_kind="inference_already_decoded")
    out={k:v.copy() for k,v in b.outputs.items()};out["time"][0,0,0]=0
    with pytest.raises(ValueError):Adapter().decode_all(Bundle(out,"x","y",0,0,b.capture_ns),e,b.capture_ns,temporal_mode="legacy_recorded_pose")
    with pytest.raises(ValueError):Adapter().decode_all(b,e,0,temporal_mode="legacy_recorded_pose")

def test_capture_alignment_and_legacy_pose_are_distinct():
    b=bundle();e=Pose(b.capture_ns+50_000_000,np.zeros(3),[0,0,0,1],np.zeros(3))
    with pytest.raises(TypeError):Adapter().decode_all(b,e,e.stamp_ns)
    p=Adapter().decode_all(b,e,e.stamp_ns,temporal_mode="legacy_recorded_pose")
    assert p.temporal_mode=="legacy_recorded_pose"
