from collections import deque
from types import SimpleNamespace
import json
import numpy as np
from experiments.d0_reaudit.trace import encode,decode,state,differences,Store,read_blob
from experiments.d0_reaudit.ekf import LegacyEKF

def test_infinite_uninitialized_lost_time_is_explicit_and_roundtrips():
    x={"lost_time":float("inf"),"hits":deque([True,False],maxlen=6),"array":np.array([1,2],dtype=np.float32)}
    wire=json.loads(json.dumps(encode(x),allow_nan=False))
    back=decode(wire)
    assert back["lost_time"]==float("inf") and back["hits"].maxlen==6
    assert back["array"].dtype==np.float32

def test_full_snapshot_includes_filter_hover_trajectory():
    node=SimpleNamespace(EKF=LegacyEKF(),hover_buf=deque([(1.,np.ones(3),20.)]),last_yaw=.2,ctrl_time=.4,optimal_poly_x=SimpleNamespace(A=np.arange(6.)))
    a=state(node)
    assert a["ekf"]["lost_time"]["value"]=="positive_infinity"
    assert a["model"]["hover_buf"]["type"]=="deque"
    assert a["polynomials"]["x"]["A"]["shape"]==[6]
    node.last_yaw=.2001
    assert differences(a,state(node))

def test_blob_dedup_and_integrity(tmp_path):
    store=Store(tmp_path/"trace",{"role":"test"})
    a=store.blob(b"payload");b=store.blob(b"payload")
    assert a==b and store.data.tell()==7
    store.close(True)
    assert read_blob(store.root,a)==b"payload"
