"""Private future reference for the original planner's supported PVA-following mode."""
import numpy as np

def future_reference(node,frame,now_ns,effective_ns):
    if not node.desire_init or node.optimal_poly_x is None:
        return {'position':frame.pose.position.copy(),'velocity':frame.pose.velocity.copy(),'acceleration':np.zeros(3),'time_ns':effective_ns,'source':'capture_pose_initial_reference'}
    if node.hovering:
        return {'position':node.desire_pos.copy(),'velocity':np.zeros(3),'acceleration':np.zeros(3),'time_ns':effective_ns,'source':'private_hover_reference'}
    dt=(effective_ns-now_ns)/1e9
    if not 0<=dt<=.1:raise ValueError('future reference horizon out of range')
    t=min(float(node.ctrl_time)+dt,float(node.traj_time));polys=[node.optimal_poly_x,node.optimal_poly_y,node.optimal_poly_z]
    return {'position':np.array([p.get_position(t) for p in polys]),'velocity':np.array([p.get_velocity(t) for p in polys]),'acceleration':np.array([p.get_acceleration(t) for p in polys]),'time_ns':effective_ns,'source':'private_existing_polynomial'}
