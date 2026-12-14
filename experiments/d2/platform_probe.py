"""Native shared-world camera perturbations; no flight planner or ground-truth input."""
import argparse,hashlib,json,time,subprocess,os,signal,functools
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from experiments.baseline_probe import load_policy,write_json
from experiments.d0_reaudit.cdr import image,odometry
from experiments.d0_reaudit.math import preprocess,observation
from coop.types import Message,Pose,Image as Pixels
from coop.sync import Synchronizer
from coop.adapter import Adapter,Bundle

def main():
    p=argparse.ArgumentParser();p.add_argument('--runtime',required=True);p.add_argument('--out',required=True);p.add_argument('--repo',required=True);p.add_argument('--viewer-off',action='store_true');a=p.parse_args()
    root=Path(a.out);root.mkdir(exist_ok=False,parents=True);runtime=Path(a.runtime)
    children=[];logs=[]
    def start(name,cmd,extra=None):
        handle=(root/(name+'.log')).open('xb');logs.append(handle)
        env=os.environ.copy();env.update(extra or {})
        proc=subprocess.Popen(cmd,stdout=handle,stderr=subprocess.STDOUT,start_new_session=True,env=env);children.append(proc);return proc
    def stop():
        for proc in reversed(children):
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                try:proc.wait(timeout=5)
                except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
        for h in logs:h.close()
    import torch,rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.serialization import serialize_message
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image,CameraInfo
    from std_msgs.msg import Bool
    model,_=load_policy(a.repo,'cuda')
    positions=np.array([[45.,-50.,2.],[45.,-53.,2.],[44.5,-48.5,2.]])
    initial=positions.copy();syncs=[Synchronizer('native-three',f'drone_{i}') for i in range(3)]
    sequences={};frames=[None]*3;counts=[0]*3;infos={};records=[];stage='startup'
    rclpy.init();node=Node('d2_platform_probe');publishers=[node.create_publisher(Odometry,f'/drone_{i}/odom',10) for i in range(3)]
    respawn=node.create_publisher(Bool,'/respawn',10)
    subscriptions=[]
    def receive(i,kind,msg):
        arrival=time.time_ns();raw=bytes(serialize_message(msg));v=odometry(raw) if kind=='odom' else image(raw)
        key=(i,kind);seq=sequences.get(key,0);sequences[key]=seq+1
        payload=Pose(v['stamp_ns'],v['position'],v['quaternion_xyzw'],v['velocity']) if kind=='odom' else Pixels(v['encoding'],v['pixels'])
        s=syncs[i];s.push(Message('native-three',f'drone_{i}',0,seq,kind,v['stamp_ns'],arrival,payload))
        for f in s.drain(arrival):frames[i]=f;counts[i]+=1
    for i in range(3):
        for kind,cls in [('rgb',Image),('depth',Image),('odom',Odometry)]:
            subscriptions.append(node.create_subscription(cls,f'/drone_{i}/{kind}',functools.partial(receive,i,kind),qos_profile_sensor_data))
        subscriptions.append(node.create_subscription(CameraInfo,f'/drone_{i}/camera_info',lambda msg,i=i:infos.update({i:{'K':list(msg.k),'width':msg.width,'height':msg.height,'frame':msg.header.frame_id}}),qos_profile_sensor_data))
    def publish():
        now=time.time_ns()
        for i,p in enumerate(positions):
            msg=Odometry();msg.header.stamp.sec=now//10**9;msg.header.stamp.nanosec=now%10**9;msg.header.frame_id='world';msg.child_frame_id=f'drone_{i}/base_link'
            msg.pose.pose.position.x,msg.pose.pose.position.y,msg.pose.pose.position.z=map(float,p);msg.pose.pose.orientation.w=1.;publishers[i].publish(msg)
    timer=node.create_timer(.02,publish)
    try:
        start('bridge',['ros2','run','ros_tcp_endpoint','default_server_endpoint','--ros-args','-p','ROS_IP:=127.0.0.1'])
        time.sleep(.5)
        start('unity',[str(runtime/'unity_three/Tracker.x86_64'),'-batchmode','-force-glcore','-screen-width','960','-screen-height','600','-screen-fullscreen','0','-logFile',str(root/'unity_player.log')],{'D2_OBSERVER_PATH':str(root/'unity_geometry.jsonl'),'D2_DISABLE_VIEWER':'1' if a.viewer_off else '0'})
        until=time.monotonic()+45
        while min(counts)<5:
            if time.monotonic()>until:raise TimeoutError('three independent native camera streams not established '+str(counts))
            rclpy.spin_once(node,timeout_sec=.005)
        stages=[('baseline',None),('perturb_0',(0,[45.,-49.5,2.])),('perturb_1',(1,[45.,-52.5,2.])),('perturb_2',(2,[44.5,-48.,2.])),('peer_blocks_target',(1,[47.5,-50.,1.7])),('restore_peer',None),('global_respawn',None)]
        for stage,change in stages:
            positions[:]=initial
            if change:positions[change[0]]=change[1]
            if stage=='global_respawn':respawn.publish(Bool(data=True))
            target=time.monotonic()+1.2
            while time.monotonic()<target:rclpy.spin_once(node,timeout_sec=.005)
            taken=[0]*3;last=[None]*3;deadline=time.monotonic()+4
            while min(taken)<5 and time.monotonic()<deadline:
                rclpy.spin_once(node,timeout_sec=.005)
                for i,f in enumerate(frames):
                    if f is None or taken[i]>=5 or f.key==last[i] or time.time_ns()-f.rgb.capture_ns>75_000_000:continue
                    last[i]=f.key;taken[i]+=1
                    x=preprocess({'pixels':f.rgb.payload.pixels,'encoding':f.rgb.payload.encoding},{'pixels':f.depth.payload.pixels,'encoding':f.depth.payload.encoding})
                    obs=observation({'quaternion_xyzw':f.pose.quaternion_xyzw,'velocity':f.pose.velocity},np.zeros(3))
                    with torch.inference_mode():out=model(torch.from_numpy(x).cuda(),torch.from_numpy(obs).cuda())
                    z={k:v.cpu().numpy() for k,v in zip(['endstate','target','cost','score','time'],out)}
                    decoded=Adapter().decode_all(Bundle.bind(z,f),f,f.ready_ns)
                    ids=np.flatnonzero(decoded.scores>.9);selected=int(ids[np.argmin(decoded.costs[ids])]) if len(ids) else None
                    fn=f'{stage}_{i}_{taken[i]:02d}.npz'
                    np.savez_compressed(root/fn,rgb=f.rgb.payload.pixels,depth=f.depth.payload.pixels,position=f.pose.position,quaternion=f.pose.quaternion_xyzw,capture_ns=np.int64(f.rgb.capture_ns),**{'output_'+k:v for k,v in z.items()})
                    records.append({'stage':stage,'source':i,'capture_ns':f.rgb.capture_ns,'image_sha256':hashlib.sha256(f.rgb.payload.pixels.tobytes()).hexdigest(),'depth_sha256':hashlib.sha256(f.depth.payload.pixels.tobytes()).hexdigest(),'file':fn,'score_max':float(decoded.scores.max()),'selected_id':selected,'target_world':None if selected is None else decoded.target_world[selected].tolist(),'pose':f.pose.position.tolist(),'ready_age_ms':(f.ready_ns-f.rgb.capture_ns)/1e6})
            print(stage,taken,'streams',counts,flush=True)
            if min(taken)<5:raise RuntimeError('insufficient fresh native frames for '+stage)
        write_json(root/'probe.json',{'status':'CAPTURED_REQUIRES_INDEPENDENT_GEOMETRY_AUDIT','three_streams':counts,'camera_info':infos,'records':records,'sync_stats':[dict(s.stats) for s in syncs],'accounting':[s.accounting() for s in syncs],'original_network':True,'truth_to_policy':False,'flight_commands':0})
    finally:
        node.destroy_node();rclpy.try_shutdown();stop()
if __name__=='__main__':main()
