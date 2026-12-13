import numpy as np
import pytest
from experiments.d0_reaudit.sampling import stratified_indices,continuous_windows

def test_dense_required_prefix_does_not_starve_late_motion():
    t=np.arange(900,dtype=np.int64)*40_000_000
    chosen=stratified_indices(t,50,range(35))
    assert len(chosen)==50 and len(set(chosen))==50
    assert max(chosen)>850 and any(600<i<750 for i in chosen)
    assert all(any(lo<=i<lo+180 for i in chosen) for lo in range(0,900,180))

def test_sampling_is_deterministic_and_reports_invalid_quota():
    t=np.arange(100,dtype=np.int64)
    assert stratified_indices(t,20,[5,99])==stratified_indices(t,20,[5,99])
    with pytest.raises(ValueError):stratified_indices(t,2,[1,2,3])

def test_continuous_is_not_sparse_and_missing_source_is_not_filled():
    w,=continuous_windows(range(200),[("reset",100)],10,20)
    assert w["frames"]==list(range(90,121))
    with pytest.raises(ValueError):continuous_windows([0,1,3,4],[("bad",2)],2,2)
