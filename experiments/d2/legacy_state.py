"""Atomic speculative E0 state. Only rejected online candidates are rolled back."""
import copy
from experiments.d0_reaudit.trace import MODEL_FIELDS

FIELDS=(*MODEL_FIELDS,'odom','optimal_poly_x','optimal_poly_y','optimal_poly_z','_d2_nms','_d2_start_override')
def snapshot(node):
    return ({k:copy.deepcopy(getattr(node,k)) for k in FIELDS if hasattr(node,k)},copy.deepcopy(node.EKF))
def restore(node,saved):
    values,ekf=saved
    for k in FIELDS:
        if k in values:setattr(node,k,values[k])
        elif hasattr(node,k):delattr(node,k)
    node.EKF=ekf
