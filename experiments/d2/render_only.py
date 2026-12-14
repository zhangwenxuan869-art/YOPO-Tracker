"""Native shared-world render-only condition; no planner/model/controller is launched."""
import argparse,collections,hashlib,json,os,signal,subprocess,time
from pathlib import Path
import numpy as np
from experiments.d0_reaudit.trace import make_executor,message_info,info_value

def main():
    p=argparse.ArgumentParser();p.add_argument('--runtime',required=True);p.add_argument('--out',required=True);p.add_argument('--seconds',type=float,default=120);a=p.parse_args()
    root=Path(a.out);root.mkdir(exist_ok=False,parents=True);runtime=Path(a.runtime)
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image
    from geometry_msgs.msg import Vector3
    from std_msgs.msg import Float32
    rclpy.init(args=[]);node=Node('d2_render_only_fixture');ex=make_executor();ex.add_node(node)
    pubs=[node.create_publisher(Odometry,f'/drone_{i}/odom',10) for i in range(3)];goal=node.create_publisher(Vector3,'/character_0/nav_goal',10);speed=node.create_publisher(Float32,'/characters/set_speed',10)
    records=[];counts=collections.Counter();subs=[];children=[];handles=[]
    def receive(source,kind,msg):
        now=time.time_ns();info=message_info(msg);stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        counts[source,kind]+=1
        records.append({'source':source,'kind':kind,'capture_ns':stamp,'callback_ns':now,'dds_source_ns':info_value(info,'source_timestamp'),'bytes':len(msg.data),'seq':counts[source,kind]})
    import functools
    for i in range(3):
        for kind in ['rgb','depth']:subs.append(node.create_subscription(Image,f'/drone_{i}/{kind}',functools.partial(receive,i,kind),qos_profile_sensor_data))
    initial=np.array(json.loads((runtime/'initial_positions.json').read_text())['positions'])
    pose_log=(root/'published_poses.jsonl').open('x');active=False;origin=None;origin_ns=None
    def pose_tick():
        now=time.time_ns();elapsed=0 if not active else time.monotonic()-origin
        for i,p in enumerate(initial):
            msg=Odometry();msg.header.stamp.sec=now//10**9;msg.header.stamp.nanosec=now%10**9;msg.header.frame_id='world';msg.child_frame_id=f'drone_{i}/base_link'
            from scipy.spatial.transform import Rotation
            angles=[.04*np.sin(elapsed*.2+i),.08*np.sin(elapsed*.17+i),.15*np.sin(elapsed*.13+i)]if active else [0.,0.,0.]
            quat=Rotation.from_euler('xyz',angles).as_quat();msg.pose.pose.orientation.x,msg.pose.pose.orientation.y,msg.pose.pose.orientation.z,msg.pose.pose.orientation.w=map(float,quat)
            q=p.copy();q[1]+=.4*np.sin(elapsed*.3+i*.2) if active else 0
            msg.pose.pose.position.x,msg.pose.pose.position.y,msg.pose.pose.position.z=map(float,q);pubs[i].publish(msg)
            pose_log.write(json.dumps({'stamp_ns':now,'source':i,'position':q.tolist(),'quaternion':quat.tolist(),'active':active},separators=(',',':'))+'\n')
    node.create_timer(.02,pose_tick)
    def start(name,cmd,extra=None):
        f=(root/(name+'.log')).open('xb');handles.append(f);env=os.environ.copy();env.update(extra or {});proc=subprocess.Popen(cmd,stdout=f,stderr=subprocess.STDOUT,start_new_session=True,env=env);children.append(proc)
    try:
        start('bridge',['ros2','run','ros_tcp_endpoint','default_server_endpoint','--ros-args','-p','ROS_IP:=127.0.0.1']);time.sleep(.5)
        start('unity',[str(runtime/'unity_three/Tracker.x86_64'),'-batchmode','-force-glcore','-screen-width','960','-screen-height','600','-screen-fullscreen','0','-logFile',str(root/'unity_player.log')],{'D2_DISABLE_VIEWER':'1','D2_OBSERVER_PATH':str(root/'unity_geometry.jsonl')})
        deadline=time.monotonic()+45
        while min(counts.get((i,'rgb'),0) for i in range(3))<10:
            ex.spin_once(timeout_sec=.005)
            if time.monotonic()>deadline:raise TimeoutError('render-only streams missing')
        records.clear();counts.clear();active=True;origin=time.monotonic();origin_ns=time.time_ns();speed.publish(Float32(data=3.));next_goal=0;next_resource=0
        resources=[]
        while time.monotonic()-origin<a.seconds:
            ex.spin_once(timeout_sec=.001);elapsed=time.monotonic()-origin
            if elapsed>=next_goal:
                points=[[55.,-50.],[55.,-47.],[50.,-47.],[50.,-50.]];v=points[int(elapsed//10)%4];goal.publish(Vector3(x=v[0],y=v[1],z=0.));next_goal+=10
            if elapsed>=next_resource:
                next_resource+=1;nv=subprocess.run(['nvidia-smi','--query-gpu=utilization.gpu,memory.used,temperature.gpu,clocks.sm,clocks_event_reasons.active,clocks_event_reasons.sw_thermal_slowdown,clocks_event_reasons.hw_thermal_slowdown,clocks_event_reasons.sw_power_cap,clocks_event_reasons.hw_power_brake_slowdown','--format=csv,noheader,nounits'],capture_output=True,text=True,timeout=2);resources.append({'elapsed_s':elapsed,'gpu_csv':nv.stdout.strip()})
        import csv
        with (root/'image_events.csv').open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(records[0]));w.writeheader();w.writerows(records)
        summary={'status':'CAPTURED_REQUIRES_ATTITUDE_AUDIT','seconds':a.seconds,'origin_ns':origin_ns,'mode':'render_only','genuine_shared_world':True,'neural_models':0,'native_flight_controllers':0,'pose_source':'explicit analytic slow translation plus roll/pitch/yaw, not a closed-loop policy','rates':{f'{i}_{k}':counts[i,k]/a.seconds for i in range(3) for k in ['rgb','depth']},'source_header_to_DDS_publish_ms':{str(i):dict(zip(['p50','p95','max'],map(float,np.percentile([(r['dds_source_ns']-r['capture_ns'])/1e6 for r in records if r['source']==i and r['kind']=='rgb'],[50,95,100])))) for i in range(3)},'D3_started':False}
        (root/'summary.json').write_text(json.dumps(summary,indent=2)+'\n');(root/'resources.json').write_text(json.dumps(resources,indent=2)+'\n');print(summary)
    finally:
        for proc in reversed(children):
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                try:proc.wait(timeout=5)
                except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL);proc.wait()
        node.destroy_node();rclpy.try_shutdown()
        for f in handles:f.close()
        pose_log.close()
if __name__=='__main__':main()
