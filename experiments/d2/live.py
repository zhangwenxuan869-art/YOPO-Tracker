"""S3 same-world independent three-agent visual loop, without fusion or peer guidance."""
import uuid,argparse,json,os,signal,subprocess,sys,time,multiprocessing as mp,functools,hashlib
from pathlib import Path
from multiprocessing import shared_memory
import numpy as np
from .service import SHAPES,gpu_service
from .actor import actor
from .direct import direct_controller
from experiments.d0_reaudit.trace import make_executor,message_info,info_value

def main():
    p=argparse.ArgumentParser();p.add_argument('--mode',choices=['S1','P3','S3','B3'],default='S3');p.add_argument('--runtime',required=True);p.add_argument('--repo',required=True);p.add_argument('--out',required=True)
    p.add_argument('--graphics',choices=['glcore','vulkan'],default='glcore');p.add_argument('--seconds',type=float,default=60);p.add_argument('--full-samples',type=int,default=6000);p.add_argument('--viewer-off',action='store_true');p.add_argument('--reset-tests',action='store_true');p.add_argument('--fault-tests',action='store_true');p.add_argument('--trace-seconds',type=float,default=30);p.add_argument('--search-hold',action='store_true');p.add_argument('--pva-feedback',action='store_true');a=p.parse_args()
    root=Path(a.out);root.mkdir(parents=True,exist_ok=False);world_id='native-E1-'+str(uuid.uuid4());runtime=Path(a.runtime);ctx=mp.get_context('spawn')
    stop=ctx.Event();gpu_ready=ctx.Event();actor_ready=[ctx.Event() for _ in range(3)];origin=ctx.Value('q',0)
    requests=ctx.Queue(12);responses=[ctx.Queue(4) for _ in range(3)]
    shms={k:shared_memory.SharedMemory(create=True,size=int(np.prod(v))*4) for k,v in SHAPES.items()};names={k:v.name for k,v in shms.items()}
    processes=[];children=[];handles=[]
    import shutil
    code_root=Path(__file__).resolve().parents[2]
    for folder in ['coop','experiments/d2']:
        shutil.copytree(code_root/folder,root/'source_snapshot'/folder,ignore=shutil.ignore_patterns('__pycache__'))
    (root/'run_config.json').write_text(json.dumps({'argv':vars(a),'source_hashes':{str(p.relative_to(code_root)):hashlib.sha256(p.read_bytes()).hexdigest() for folder in ['coop','experiments/d2'] for p in (code_root/folder).rglob('*') if p.is_file() and '__pycache__' not in p.parts},'world_id':world_id,'world_epoch_and_source_generation_separate':True},indent=2)+'\n')
    def start(name,command,extra=None):
        f=(root/(name+'.log')).open('xb');handles.append(f);env=os.environ.copy();env.update(extra or {})
        proc=subprocess.Popen(command,stdout=f,stderr=subprocess.STDOUT,start_new_session=True,env=env);children.append((name,proc));return proc
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.serialization import serialize_message
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import PoseStamped,Vector3,Pose
    from std_msgs.msg import Bool,UInt64,Float32,String
    from quadrotor_msgs.msg import PositionCommand
    rclpy.init();node=Node('d2_independent_evaluator');executor=make_executor();executor.add_node(node);logs={n:(root/(n+'.jsonl')).open('x') for n in ['evaluation','scenario','resources']}
    def log(kind,row):logs[kind].write(json.dumps(row,allow_nan=False,separators=(',',':'))+'\n');logs[kind].flush()
    own={};seqs={};subscriptions=[];epochs=[0]*3;world_epoch=0;start_steps={};last_steps={}
    def receive(topic,msg):
        now=time.time_ns();seq=seqs.get(topic,0);seqs[topic]=seq+1
        info=message_info(msg);row={'topic':topic,'wall_ns':now,'seq':seq,'dds_source_ns':info_value(info,'source_timestamp'),'rclpy_take_ns':info_value(info,'rclpy_take_wall_ns')}
        if hasattr(msg,'header'):row['stamp_ns']=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec;row['frame_id']=msg.header.frame_id
        if isinstance(msg,Odometry):
            p=msg.pose.pose.position;q=msg.pose.pose.orientation;v=msg.twist.twist.linear
            row.update(position=[p.x,p.y,p.z],quaternion=[q.x,q.y,q.z,q.w],velocity=[v.x,v.y,v.z])
            if topic.startswith('/drone_'):own[int(topic.split('/')[1].split('_')[1])]=(now,row['position'],row['velocity'])
        elif isinstance(msg,PositionCommand):
            row.update(raw_sha256=hashlib.sha256(bytes(serialize_message(msg))).hexdigest(),position=[msg.position.x,msg.position.y,msg.position.z],velocity=[msg.velocity.x,msg.velocity.y,msg.velocity.z],acceleration=[msg.acceleration.x,msg.acceleration.y,msg.acceleration.z],yaw=msg.yaw,yaw_dot=msg.yaw_dot,flag=int(msg.trajectory_flag))
        elif isinstance(msg,UInt64):
            row['steps']=int(msg.data);clock=row['dds_source_ns'] or now;start_steps.setdefault(topic,(clock,int(msg.data)));last_steps[topic]=(clock,int(msg.data))
        elif isinstance(msg,PoseStamped):row['position']=[msg.pose.position.x,msg.pose.position.y,msg.pose.position.z]
        log('evaluation',row)
    for i in range(3):
        for name,cls in [('odom',Odometry),('integration_steps',UInt64),('position_cmd_accepted',PositionCommand),('target_raw',PoseStamped),('target_filtered',PoseStamped)]:
            topic=f'/drone_{i}/{name}';subscriptions.append(node.create_subscription(cls,topic,functools.partial(receive,topic),qos_profile_sensor_data))
    subscriptions.append(node.create_subscription(Odometry,'/character_0/odom',functools.partial(receive,'/character_0/odom'),qos_profile_sensor_data))
    target_pose=node.create_publisher(Pose,'/character_0/set_pose',10);goal=node.create_publisher(Vector3,'/character_0/nav_goal',10);speed=node.create_publisher(Float32,'/characters/set_speed',10);global_reset=node.create_publisher(Bool,'/respawn',10)
    resets=[node.create_publisher(Bool,f'/drone_{i}/respawn',10) for i in range(3)]
    epoch_commands=[node.create_publisher(String,f'/drone_{i}/reset_epoch',10) for i in range(3)]
    def reset(which):
        nonlocal world_epoch
        now=time.time_ns()
        if which=='global':
            world_epoch+=1;global_reset.publish(Bool(data=True));selected=range(3)
            pose=Pose();pose.position.x=50.;pose.position.y=-50.;pose.position.z=1.;pose.orientation.w=1.;target_pose.publish(pose)
            log('scenario',{'kind':'target_set_pose','wall_ns':time.time_ns(),'world_epoch':world_epoch,'position':[50.,-50.,1.]})
        else:selected=[int(which)]
        for i in selected:
            epochs[i]+=1;epoch_commands[i].publish(String(data=json.dumps({"world_epoch":world_epoch,"wall_ns":now,"source_generation":epochs[i]})));resets[i].publish(Bool(data=True))
        log('scenario',{'kind':'reset','which':which,'wall_ns':now,'epochs':epochs.copy(),'world_epoch':world_epoch})
    initial=json.loads((runtime/'initial_positions.json').read_text())['positions'];ready_since=None;outcome='FAILED'
    try:
        if a.mode=='S3':
            gpu=ctx.Process(target=gpu_service,args=(a.repo,names,requests,responses,gpu_ready,stop,str(root),a.fault_tests,world_id),name='S3_CUDA_owner');gpu.start();processes.append(gpu)
            for i in range(3):
                proc=ctx.Process(target=actor,args=(i,a.repo,names,requests,responses[i],actor_ready[i],stop,origin,str(root),a.full_samples,world_id,a.fault_tests,a.trace_seconds,a.search_hold,True,a.pva_feedback),name=f'E1_private_actor_{i}');proc.start();processes.append(proc)
        else:
            groups=[[i] for i in range(3)] if a.mode=='P3' else [[0,1,2]]
            for group in groups:
                proc=ctx.Process(target=direct_controller,args=(group,a.mode,a.repo,names,actor_ready,gpu_ready,stop,origin,str(root),a.full_samples,world_id,a.fault_tests,a.trace_seconds,a.search_hold,a.pva_feedback),name=a.mode+'_CUDA_context_'+str(group));proc.start();processes.append(proc)
        start('bridge',['ros2','run','ros_tcp_endpoint','default_server_endpoint','--ros-args','-p','ROS_IP:=127.0.0.1'])
        time.sleep(.5)
        start('controllers',['ros2','launch',str(Path(__file__).with_name('native.launch.py'))])
        start('unity',[str(runtime/'unity_three/Tracker.x86_64'),'-batchmode','-force-'+a.graphics,'-screen-width','960','-screen-height','600','-screen-fullscreen','0','-logFile',str(root/'unity_player.log')],{'D2_OBSERVER_PATH':str(root/'unity_geometry.jsonl'),'D2_DISABLE_VIEWER':'1' if a.viewer_off else '0','D2_TARGET_SPEED':'3'})
        deadline=time.monotonic()+90
        while origin.value==0:
            executor.spin_once(timeout_sec=.002)
            if any(p.exitcode is not None for p in processes) or any(p.poll() is not None for _,p in children):raise RuntimeError('startup component exited')
            if time.monotonic()>deadline:raise TimeoutError('valid complete three-agent start not established '+str(own))
            stable=len(own)==3 and all(time.time_ns()-own[i][0]<250_000_000 and np.linalg.norm(np.array(own[i][1])-initial[i])<.35 and np.linalg.norm(own[i][2])<.25 for i in range(3))
            ready=gpu_ready.is_set() and all(e.is_set() for e in actor_ready) and all((root/f'agent_{i}/perception_ready.json').exists() for i in range(3))
            if stable and ready:
                if ready_since is None:ready_since=time.monotonic()
                if time.monotonic()-ready_since>=1:
                    origin.value=((time.time_ns()+1_000_000_000)//100_000_000)*100_000_000
                    speed.publish(Float32(data=3.));log('scenario',{'kind':'target_speed','speed_mps':3.,'wall_ns':time.time_ns()})
                    try:
                        graph=[{'node':name,'namespace':namespace,'subscriptions':node.get_subscriber_names_and_types_by_node(name,namespace)} for name,namespace in node.get_node_names_and_namespaces()]
                        (root/'ros_graph.json').write_text(json.dumps(graph,indent=2)+'\n')
                    except Exception as exc:log('scenario',{'kind':'graph_error','error':str(exc)})
                    log('scenario',{'kind':'valid_start','origin_ns':origin.value,'own':own,'initial':initial,'pids':{p.name:p.pid for p in processes}})
            else:ready_since=None
        next_goal=0;next_resource=0;last_print=-1;did_single=did_global=False
        import psutil
        watchers={p.pid:psutil.Process(p.pid) for p in processes};watchers[os.getpid()]=psutil.Process();
        for _,child in children:
            parent=psutil.Process(child.pid);watchers[child.pid]=parent
            for descendant in parent.children(recursive=True):watchers[descendant.pid]=descendant
        waypoints=[[55.,-50.],[55.,-47.],[50.,-47.],[50.,-50.]]
        while (time.time_ns()-origin.value)/1e9<a.seconds:
            executor.spin_once(timeout_sec=.001);elapsed=(time.time_ns()-origin.value)/1e9
            if any(p.exitcode is not None for p in processes):raise RuntimeError('actor or inference service exited')
            if any(p.poll() is not None for _,p in children):raise RuntimeError('renderer or native controller exited')
            if elapsed>=max(5,next_goal):
                index=int(max(0,elapsed-5)//10)%len(waypoints);point=waypoints[index];msg=Vector3(x=float(point[0]),y=float(point[1]),z=0.);now=time.time_ns();goal.publish(msg);next_goal=5+(int(max(0,elapsed-5)//10)+1)*10
                log('scenario',{'kind':'goal','elapsed_s':elapsed,'wall_ns':now,'point':point,'goal_index':index})
            if a.reset_tests and elapsed>=min(20,a.seconds*.35) and not did_single:reset(1);did_single=True
            if a.reset_tests and elapsed>=min(40,a.seconds*.7) and not did_global:reset('global');did_global=True
            if elapsed>=next_resource:
                next_resource=elapsed+1;resource={}
                for pid,proc in watchers.items():
                    try:m=proc.memory_full_info();resource[str(pid)]={'rss':m.rss,'pss':getattr(m,'pss',None),'cpu_percent':proc.cpu_percent()}
                    except psutil.Error:pass
                nv=subprocess.run(['nvidia-smi','--query-gpu=utilization.gpu,memory.used,temperature.gpu,clocks.sm','--format=csv,noheader,nounits'],capture_output=True,text=True,timeout=2)
                log('resources',{'elapsed_s':elapsed,'wall_ns':time.time_ns(),'processes':resource,'gpu_csv':nv.stdout.strip(),'gpu_query_status':nv.returncode,'system_cpu_percent':psutil.cpu_percent(),'system_available_memory':psutil.virtual_memory().available})
            if int(elapsed)//10!=last_print:
                last_print=int(elapsed)//10;print('LIVE',round(elapsed,1),'cycles',int(elapsed*10),'epochs',epochs,'positions',{i:[round(x,2) for x in v[1]] for i,v in own.items()},flush=True)
        outcome='COMPLETED';log('scenario',{'kind':'end','wall_ns':time.time_ns(),'seconds':a.seconds})
        stop.set();tail_until=time.monotonic()+.8
        while time.monotonic()<tail_until:executor.spin_once(timeout_sec=.005)
        log('scenario',{'kind':'truth_tail_end','wall_ns':time.time_ns()})
    finally:
        stop.set()
        for proc in reversed(processes):
            proc.join(timeout=10)
            if proc.is_alive():proc.terminate();proc.join(timeout=3)
        for name,proc in reversed(children):
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                try:proc.wait(timeout=5)
                except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
        rtf={}
        for topic,(end,count) in last_steps.items():
            begin,n=start_steps[topic];rtf[topic]=((count-n)/1000)/((end-begin)/1e9) if end>begin else None
        (root/'run_result.json').write_text(json.dumps({'status':outcome,'mode':a.mode,'seconds':a.seconds,'origin_ns':origin.value,'world_id':world_id,'private_processes':3 if a.mode in ['P3','S3'] else 1,'private_state_contexts':3,'cuda_model_owners':3 if a.mode=='P3' else 1,'viewer_off':a.viewer_off,'graphics_backend':a.graphics,'search_terminal_hold':a.search_hold,'pva_feedback':a.pva_feedback,'native_step_RTF':rtf,'process_exitcodes':{p.name:p.exitcode for p in processes},'D3_started':False},indent=2)+'\n')
        node.destroy_node();rclpy.try_shutdown()
        for f in logs.values():f.close()
        for f in handles:f.close()
        for h in shms.values():h.close();h.unlink()
if __name__=='__main__':main()
