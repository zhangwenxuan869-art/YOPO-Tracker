"""Swap a locally computed pending candidate without interrupting active 50Hz control."""
import copy
from .legacy_state import restore

CONTROL_FIELDS=('ctrl_time','desire_pos','desire_vel','desire_acc','optimal_poly_x','optimal_poly_y','optimal_poly_z')
def activate_candidate(node,candidate,new_trajectory):
    current={k:getattr(node,k) for k in CONTROL_FIELDS}
    current_yaw=node.last_yaw;current_odom=node.odom
    was_searching=node.searching;search_rate=node.search_yaw_dot
    restore(node,candidate)
    node.odom=current_odom;node.last_yaw=current_yaw
    if node.searching and was_searching:node.search_yaw_dot=search_rate
    if new_trajectory:
        # Original control_pub advances before sampling. First sample at t0 is t=0.
        node.ctrl_time=-node.ctrl_dt
    else:
        for k,v in current.items():setattr(node,k,v)
