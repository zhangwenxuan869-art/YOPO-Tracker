"""Private E0 estimator/reference per source; only tagged RGB-D/PVA enter S3."""
import array,argparse,copy,functools,hashlib,json,os,queue,runpy,sys,time,traceback
from pathlib import Path
import numpy as np
from coop.types import Message,Pose,Image as Pixels
from coop.sync import Synchronizer
from coop.freeze import InputGate,claim_result_slot
from coop.adapter import Adapter,Bundle
from coop.control import native_search_hold
from coop.reference import future_reference
from experiments.d0_reaudit.cdr import image,odometry
from experiments.d0_reaudit.math import preprocess,observation
from experiments.d0_reaudit.trace import state,MODEL_FIELDS,make_executor,message_info,info_value
from .service import buffers
from .legacy_factory import make_node
from .legacy_state import snapshot as snapshot_legacy,restore as restore_legacy
from .record import Recorder
from .activation import activate_candidate
from .raw_writer import RawWriter

CALIB_ID='native480x270_f233826861_mount_forward016'
def actor(source,repo,names,requests,response,ready,stop,origin,out,full_samples=6000,world_id="native-independent-E1",faults=False,trace_seconds=30,search_hold=False,standalone=True,pva_feedback=False):
    import torch,rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.serialization import serialize_message
    from sensor_msgs.msg import Image
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Bool,String
    from geometry_msgs.msg import PoseStamped
    torch.set_num_threads(1);root=Path(out)/f'agent_{source}';root.mkdir(parents=True,exist_ok=True)
    (root/'raw').mkdir(exist_ok=True);raw_writer=RawWriter(root)
    logs={k:(root/(k+'.jsonl')).open('x') for k in ['inputs','policies','commands','events','cycles']}
    def emit(kind,row):logs[kind].write(json.dumps(row,allow_nan=False,separators=(',',':'))+'\n');logs[kind].flush()
    handles,arrays=buffers(names)
    if not rclpy.ok():rclpy.init(args=['--ros-args','-r',f'__ns:=/drone_{source}','-r',f'__node:=d2_actor_{source}'] if standalone else [])
    node,provider,cls,cfg=make_node(source,repo,namespace=None if standalone else f'/drone_{source}',settings_override={'plan_from_reference':True} if pva_feedback else None)
    sync=Synchronizer(world_id,f'drone_{source}',calib_id=CALIB_ID,event_sink=lambda event:emit("events",{"kind":"sync_decision","world_id":world_id,"source":source,**event}));gate=InputGate(sync)
    epoch=0;latest=None;latest_odom=None;sequences={};pending={};busy=set();active=None;active_after=0;last_cycle=-1;last_control_tick=-1;saved=0;diag=[];pending_activation=None;pending_log=None;trajectory_origin_ns=None
    real_control=node.ctrl_pub
    diag_publishers={k:node.create_publisher(PoseStamped,k,10) for k in ['target_raw','target_filtered']}
    class Diagnostic:
        def __init__(self,kind):self.kind=kind
        def publish(self,msg):diag.append((self.kind,msg))
        def get_subscription_count(self):return 0
    node.target_pub=Diagnostic('target_raw');node.ekf_pub=Diagnostic('target_filtered')
    class Control:
        def publish(self,msg):
            if active is None or active.epoch!=sync.epoch or active.world_epoch!=sync.world_epoch or time.time_ns()<active_after:return False
            bridge=native_search_hold(node,msg,search_hold,pva_feedback)
            msg.header.frame_id='world';stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            raw=bytes(serialize_message(msg))
            emit('commands',{'publish_ns':time.time_ns(),'command_stamp_ns':stamp,'key':active.key,'capture_ns':active.rgb.capture_ns,'fingerprint':active.fingerprint,'calib_id':CALIB_ID,'effective_ns':active_after,'raw_sha256':hashlib.sha256(raw).hexdigest(),'position':[msg.position.x,msg.position.y,msg.position.z],'velocity':[msg.velocity.x,msg.velocity.y,msg.velocity.z],'acceleration':[msg.acceleration.x,msg.acceleration.y,msg.acceleration.z],'yaw':msg.yaw,'yaw_dot':msg.yaw_dot,'trajectory_flag':int(msg.trajectory_flag),'control_bridge':bridge})
            real_control.publish(msg);return True
    node.ctrl_pub=Control()
    recorder=Recorder(node,root/'callback_trace',{'stage':'D2','source':source,'world_id':world_id,'settings':cfg,'repo':repo,'control_frame_id':'world','search_terminal_hold':search_hold,'pva_feedback':pva_feedback,'schema_extension':'explicit candidate transactions and field assignments'},trace_seconds,lambda:None if active is None else {'key':active.key,'fingerprint':active.fingerprint})
    provider.recorder=recorder
    def receive(kind,msg):
        nonlocal latest,latest_odom
        now=time.time_ns();info=message_info(msg);raw=bytes(serialize_message(msg));value=odometry(raw) if kind=='odom' else image(raw)
        seq=sequences.get(kind,0);sequences[kind]=seq+1
        payload=Pose(value['stamp_ns'],value['position'],value['quaternion_xyzw'],value['velocity']) if kind=='odom' else Pixels(value['encoding'],value['pixels'])
        ok=sync.push(Message(sync.world_id,sync.source,epoch,seq,kind,value['stamp_ns'],now,payload,CALIB_ID,sync.world_epoch))
        emit('inputs',{'topic':f'/drone_{source}/{kind}','epoch':epoch,'world_epoch':sync.world_epoch,'seq':seq,'capture_ns':value['stamp_ns'],'arrival_ns':now,'sha256':hashlib.sha256(raw).hexdigest(),'bytes':len(raw),'dds_source_ns':info_value(info,'source_timestamp'),'rclpy_take_ns':info_value(info,'rclpy_take_wall_ns'),'admitted':ok,'pose':None if kind!='odom' else {'position':value['position'].tolist(),'quaternion':value['quaternion_xyzw'].tolist(),'velocity':value['velocity'].tolist()},'calib_id':CALIB_ID})
        if kind=='odom':latest_odom=msg;node.callback_odometry(msg)
        for frame in sync.drain(now):
            latest=frame
            emit("events",{"kind":"paired","key":frame.key,"rgb_capture_ns":frame.rgb.capture_ns,"depth_capture_ns":frame.depth.capture_ns,"rgb_seq":frame.rgb.seq,"depth_seq":frame.depth.seq,"ready_ns":frame.ready_ns,"bracket_ns":frame.bracket_ns,"fingerprint":frame.fingerprint})
            if not (root/"perception_ready.json").exists():(root/"perception_ready.json").write_text(json.dumps({"key":frame.key,"ready_ns":frame.ready_ns}))
    subscriptions=[]
    for kind,typ in [('rgb',Image),('depth',Image),('odom',Odometry)]:subscriptions.append(node.create_subscription(typ,f'/drone_{source}/{kind}',functools.partial(receive,kind),qos_profile_sensor_data))
    def reset(msg):
        nonlocal epoch,latest,active,active_after,pending_activation,pending_log,trajectory_origin_ns
        command=json.loads(msg.data)
        if command["source_generation"]<=epoch:return
        now=time.time_ns()
        if pending_activation is not None:
            old_ticket=pending_activation[0];recorder.cancelled({'key':old_ticket.key,'fingerprint':old_ticket.fingerprint})
        epoch=int(command["source_generation"]);gate.reset(epoch,now,command["world_epoch"]);latest=None;active=None;active_after=0;pending_activation=None;pending_log=None;trajectory_origin_ns=None;node.callback_respawn(Bool(data=True))
        emit('events',{'kind':'reset','epoch':epoch,'wall_ns':now,'inflight':len(pending),'world_epoch':sync.world_epoch})
    subscriptions.append(node.create_subscription(String,f'/drone_{source}/reset_epoch',reset,10))
    def plan():
        nonlocal last_cycle
        now=time.time_ns();base=origin.value
        if base<=0 or now<base:return
        cycle=(now-base)//100_000_000
        if cycle==last_cycle:return
        tick=base+cycle*100_000_000;reason=None
        try:
            if latest is None or not node.odom_init:raise ValueError('no_synchronized_frame')
            odom_stamp=latest_odom.header.stamp.sec*10**9+latest_odom.header.stamp.nanosec
            if now-odom_stamp>100_000_000:raise ValueError('own_body_state_older_than_100ms')
            slot=next((s for s in [0,1] if s not in busy),None)
            if slot is None:raise ValueError('all_slots_busy')
            t=gate.freeze(latest,now,int(cycle),tick+90_000_000,tick+100_000_000)
            reference=future_reference(node,latest,now,t.effective_ns) if pva_feedback else None
            pose={'quaternion_xyzw':latest.pose.quaternion_xyzw,'velocity':reference['velocity'] if reference is not None else latest.pose.velocity}
            start=time.perf_counter_ns();xx=preprocess({'pixels':latest.rgb.payload.pixels,'encoding':latest.rgb.payload.encoding},{'pixels':latest.depth.payload.pixels,'encoding':latest.depth.payload.encoding})
            acc=reference['acceleration'].copy() if reference is not None else np.zeros(3) if node.desire_acc is None else node.desire_acc.copy();oo=observation(pose,acc)
            arrays['image'][source,slot]=xx[0];arrays['obs'][source,slot]=oo[0];busy.add(slot)
            input_digest=hashlib.sha256(xx.tobytes()+oo.tobytes()).hexdigest()
            pending[t.key]=(t,latest,xx,oo,acc,slot,(time.perf_counter_ns()-start)/1e6,input_digest,reference)
            requests.put({'source':source,'slot':slot,'key':t.key,'fingerprint':t.fingerprint,'cycle':int(cycle),'enqueue_ns':time.time_ns(),'input_digest':input_digest})
        except ValueError as e:
            reason=str(e)
            if now-tick<20_000_000:return
        last_cycle=cycle
        emit('cycles',{'cycle':int(cycle),'tick_ns':tick,'wall_ns':now,'epoch':epoch,'request':reason is None,'reason':reason})
    def ros_images(frame):
        result=[]
        for m in [frame.depth,frame.rgb]:
            z=Image();z.header.stamp.sec=m.capture_ns//10**9;z.header.stamp.nanosec=m.capture_ns%10**9;z.header.frame_id=f'drone_{source}/camera_optical';z.height=m.payload.pixels.shape[0];z.width=m.payload.pixels.shape[1];z.encoding=m.payload.encoding;z.step=z.width*(2 if m.kind=='depth' else 3);z.data=array.array("B",m.payload.pixels.tobytes());result.append(z)
        return result
    def results():
        nonlocal pending_activation
        while True:
            try:r=response.get_nowait()
            except queue.Empty:return
            key=tuple(r['key']);busy_before=sorted(busy)
            try:context=claim_result_slot(pending,busy,r)
            except (ValueError,LookupError) as exc:
                emit('events',{'kind':'foreign_response_rejected','key':key,'reason':str(exc),'busy_before':busy_before,'busy_after':sorted(busy),'wall_ns':time.time_ns()});continue
            ticket,frame,xx,oo,acc,slot,prep_ms,input_digest,reference=context
            try:
                ticket,frame=gate.complete(key,r['fingerprint'],time.time_ns())
                proposal=Adapter().decode_all(Bundle.bind(r['outputs'],frame),frame,time.time_ns())
            except (ValueError,TypeError) as e:
                emit('events',{'kind':'result_rejected','key':key,'reason':str(e),'wall_ns':time.time_ns()});continue
            cpu_start=time.perf_counter_ns();before=state(node);saved_state=snapshot_legacy(node);old_poly=node.optimal_poly_x;recorder.begin({"key":frame.key,"fingerprint":frame.fingerprint});diag.clear()
            original_odom=node.odom;aligned=copy.deepcopy(latest_odom)
            aligned.header.stamp.sec=frame.rgb.capture_ns//10**9;aligned.header.stamp.nanosec=frame.rgb.capture_ns%10**9
            aligned.pose.pose.position.x,aligned.pose.pose.position.y,aligned.pose.pose.position.z=map(float,frame.pose.position)
            aligned.pose.pose.orientation.x,aligned.pose.pose.orientation.y,aligned.pose.pose.orientation.z,aligned.pose.pose.orientation.w=map(float,frame.pose.quaternion_xyzw)
            aligned.twist.twist.linear.x,aligned.twist.twist.linear.y,aligned.twist.twist.linear.z=map(float,frame.pose.velocity)
            node.callback_odometry(aligned);recorder.assign("desire_acc",acc.copy())
            if not pva_feedback:
                t_own=original_odom.header.stamp.sec*10**9+original_odom.header.stamp.nanosec
                horizon=(ticket.effective_ns-t_own)/1e9
                if not 0<=horizon<=.15:
                    restore_legacy(node,saved_state);recorder.finish(False)
                    emit('events',{'kind':'ego_prediction_horizon_rejected','key':frame.key,'horizon_s':horizon});continue
                p_own=np.array([original_odom.pose.pose.position.x,original_odom.pose.pose.position.y,original_odom.pose.pose.position.z])
                v_own=np.array([original_odom.twist.twist.linear.x,original_odom.twist.twist.linear.y,original_odom.twist.twist.linear.z])
                recorder.assign('_d2_start_override',np.stack([p_own+v_own*horizon,v_own]))
            if reference is not None:
                recorder.assign("desire_pos",reference["position"].copy());recorder.assign("desire_vel",reference["velocity"].copy())
            provider.current=r['outputs'];provider.expected_x=xx;provider.expected_obs=oo
            node.callback_images(*ros_images(frame))
            if faults and ticket.cycle==120 and source==0:time.sleep(.06)
            end=time.time_ns()
            if end>ticket.deadline_ns:
                restore_legacy(node,saved_state);recorder.finish(False)
                from experiments.d0_reaudit.trace import differences
                if differences(state(node),before):raise RuntimeError("speculative state rollback mismatch")
                emit('events',{'kind':'postprocess_deadline_rejected','key':key,'wall_ns':end,'cpu_wall_ms':(time.perf_counter_ns()-cpu_start)/1e6,'gate_admission_ms':(end-ticket.freeze_ns)/1e6,'rollback_verified':True});continue
            recorder.assign("odom",original_odom);recorder.assign("_d2_start_override",None)
            new_trajectory=node.optimal_poly_x is not old_poly
            candidate=snapshot_legacy(node);recorder.prepared(new_trajectory)
            record_context=(ticket,frame,xx,oo,acc,prep_ms,reference,r,proposal,before,aligned,original_odom,end,list(diag))
            restore_legacy(node,saved_state);recorder.deferred()
            pending_activation=(ticket,frame,candidate,new_trajectory,record_context)
    def apply_due(now):
        nonlocal pending_activation,active,active_after,pending_log,trajectory_origin_ns
        if pending_activation is None:return
        ticket,frame,candidate,new_trajectory,context=pending_activation
        if now<ticket.effective_ns:return
        pending_activation=None
        if now>ticket.effective_ns+10_000_000 or frame.epoch!=sync.epoch or frame.world_epoch!=sync.world_epoch:
            recorder.cancelled({'key':frame.key,'fingerprint':frame.fingerprint})
            emit('events',{'kind':'activation_missed','key':frame.key,'wall_ns':now,'effective_ns':ticket.effective_ns});return
        activate_candidate(node,candidate,new_trajectory)
        if new_trajectory:trajectory_origin_ns=ticket.effective_ns
        active=frame;active_after=ticket.effective_ns
        recorder.activated({'key':frame.key,'fingerprint':frame.fingerprint},new_trajectory)
        pending_log=context
        emit('events',{'kind':'candidate_activated','key':frame.key,'wall_ns':now,'effective_ns':active_after})
    def write_applied():
        nonlocal pending_log,saved
        if pending_log is None:return
        ticket,frame,xx,oo,acc,prep_ms,reference,r,proposal,before,aligned,original_odom,end,messages=pending_log
        pending_log=None
        for kind,msg in messages:
            msg.header.stamp.sec=frame.rgb.capture_ns//10**9;msg.header.stamp.nanosec=frame.rgb.capture_ns%10**9;msg.header.frame_id='world';diag_publishers[kind].publish(msg)
        rawfile=None
        if saved<full_samples:
            rawfile=f'raw/{saved:06d}.npz';saved+=1
            if not raw_writer.submit(rawfile,dict(rgb=frame.rgb.payload.pixels,depth=frame.depth.payload.pixels,position=frame.pose.position,quaternion=frame.pose.quaternion_xyzw,velocity=frame.pose.velocity,reference_acc=acc,input_obs=oo,ros_odom_aligned=np.frombuffer(bytes(serialize_message(aligned)),dtype='u1'),ros_odom_latest=np.frombuffer(bytes(serialize_message(original_odom)),dtype='u1'),cycle=np.int64(ticket.cycle),capture_ns=np.int64(ticket.capture_ns),**{'output_'+k:v for k,v in r['outputs'].items()})):
                emit('events',{'kind':'raw_record_queue_full','key':frame.key});rawfile=None
        emit('policies',{'cycle':ticket.cycle,'key':frame.key,'capture_ns':ticket.capture_ns,'freeze_ns':ticket.freeze_ns,'ready_ns':frame.ready_ns,'candidate_ready_ns':end,'adopt_ns':time.time_ns(),'effective_ns':active_after,'fingerprint':frame.fingerprint,'calib_id':CALIB_ID,'pose_bracket_ns':frame.bracket_ns,'pose_at_capture':{'position':frame.pose.position.tolist(),'quaternion':frame.pose.quaternion_xyzw.tolist(),'velocity':frame.pose.velocity.tolist()},'raw_file':rawfile,'planning_reference':None if reference is None else {k:v.tolist() if isinstance(v,np.ndarray) else v for k,v in reference.items()},'preprocess_ms':prep_ms,'postprocess_ms':(end-ticket.freeze_ns)/1e6-r['service_wall_ms']-r['queue_ms'],'service':{k:v for k,v in r.items() if k not in ['outputs']},'before':before,'after':state(node),'targets':proposal.target_world.tolist(),'scores':proposal.scores.tolist(),'costs':proposal.costs.tolist(),'target_raw':None if not messages else [[v.pose.position.x,v.pose.position.y,v.pose.position.z] for k,v in messages if k=='target_raw'],'target_filtered':None if node.ekf_target is None else node.ekf_target.tolist(),'accepted':node._d2_nms['accepted'],'selection':node._d2_nms,'searching':node.searching,'hovering':node.hovering})
    def service_step():
        nonlocal last_control_tick
        results();now=time.time_ns();apply_due(now);base=origin.value
        if base>0 and now>=base:
            tick=(now-base)//20_000_000
            if tick!=last_control_tick:
                missed=max(0,tick-last_control_tick-1) if last_control_tick>=0 else 0
                if missed:emit('events',{'kind':'control_ticks_missed','count':int(missed),'wall_ns':now})
                last_control_tick=tick
                if active is not None and now>=active_after:
                    if trajectory_origin_ns is not None and node.ctrl_time is not None and not node.hovering:recorder.assign("ctrl_time",(now-trajectory_origin_ns)/1e9-node.ctrl_dt)
                    node.control_pub()
        write_applied();plan()
    def cleanup():
        (root/'summary.json').write_text(json.dumps({'source':source,'epoch':epoch,'sync_stats':dict(sync.stats),'gate_stats':dict(gate.stats),'accounting':sync.accounting(),'raw_samples':saved,'cancelled_on_shutdown':len(pending),'postprocessing_cuda_owned':False,'policy_device':node.device},indent=2)+'\n')
        recorder.close();raw_writer.close();node.destroy_node()
        if standalone:rclpy.try_shutdown()
        for f in logs.values():f.close()
        for h in handles.values():h.close()
    ready.set()
    if not standalone:return {'node':node,'close':cleanup,'step':service_step}
    executor=make_executor();executor.add_node(node)
    try:
        while not stop.is_set():
            executor.spin_once(timeout_sec=.0005);service_step()
    except BaseException:
        (root/'error.txt').write_text(traceback.format_exc());raise
    finally:cleanup()
