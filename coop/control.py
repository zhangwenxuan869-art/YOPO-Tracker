"""Local native-controller mode handoff. No target truth, peers or joint planning."""
def native_search_hold(node,message,enabled=False,pva_feedback=False):
    original=int(message.trajectory_flag);reason=None
    if pva_feedback:
        message.trajectory_flag=message.TRAJECTORY_STATUS_EMPTY;reason='explicit_native_PVA_feedback_variant'
    elif (enabled and node.searching and node.ctrl_time is not None
            and node.ctrl_time>=node.traj_time-1e-10):
        message.trajectory_flag=message.TRAJECTORY_STATUS_EMPTY
        reason='completed_search_braking_position_hold'
    return {'original_flag':original,'applied_flag':int(message.trajectory_flag),'reason':reason}
