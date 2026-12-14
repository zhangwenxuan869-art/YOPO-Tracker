"""Synthetic ROS/IPC integration regression, explicitly not visual tracking evidence."""
import argparse,array,json,time,hashlib,threading
from pathlib import Path
from multiprocessing import shared_memory
from types import SimpleNamespace
import numpy as np
from .actor import actor
from .direct import LocalQueue
from .service import SHAPES,buffers
from experiments.d0_reaudit.trace import make_executor

def main():
    p=argparse.ArgumentParser();p.add_argument('--repo',required=True);p.add_argument('--out',required=True);a=p.parse_args()
    root=Path(a.out);root.mkdir(exist_ok=False,parents=True)
    import rclpy
    from rclpy.node import Node
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image
    rclpy.init(args=[]);publisher=Node('synthetic_source_fixture')
    stop=threading.Event();origin=SimpleNamespace(value=time.time_ns()+500_000_000)
    handles={k:shared_memory.SharedMemory(create=True,size=int(np.prod(v))*4) for k,v in SHAPES.items()};names={k:v.name for k,v in handles.items()}
    local,arrays=buffers(names);request=LocalQueue();response=[LocalQueue() for _ in range(3)];engines=[];executors=[];pubs=[]
    try:
        for source in range(3):
            e=actor(source,a.repo,names,request,response[source],threading.Event(),stop,origin,str(root),0,'synthetic-regression-only',False,0,False,standalone=False)
            engines.append(e);ex=make_executor();ex.add_node(e['node']);executors.append(ex)
            pubs.append({kind:publisher.create_publisher(cls,f'/drone_{source}/{kind}',10) for kind,cls in [('odom',Odometry),('rgb',Image),('depth',Image)]})
        begin=time.monotonic();next_pub=0;seq=0
        while time.monotonic()-begin<6:
            now=time.time_ns();elapsed=time.monotonic()-begin
            if elapsed>=next_pub:
                next_pub+=.02;seq+=1
                for source in range(3):
                    odom=Odometry();odom.header.stamp.sec=now//10**9;odom.header.stamp.nanosec=now%10**9;odom.header.frame_id='world';odom.child_frame_id=f'drone_{source}/base_link';odom.pose.pose.orientation.w=1.;odom.pose.pose.position.x=45.;odom.pose.pose.position.y=-50.+source*2;odom.pose.pose.position.z=2.;pubs[source]['odom'].publish(odom)
                    if seq%3==0:
                        for kind in ['rgb','depth']:
                            msg=Image();msg.header=odom.header;msg.height=270;msg.width=480;msg.encoding='rgb8' if kind=='rgb' else '16UC1';msg.step=480*(3 if kind=='rgb' else 2)
                            data=np.full((270,480,3),60+source,dtype='u1') if kind=='rgb' else np.full((270,480),5000,dtype='u2');msg.data=array.array('B',data.tobytes());pubs[source][kind].publish(msg)
            for ex,engine in zip(executors,engines):ex.spin_once(timeout_sec=0);engine['step']()
            while request.items:
                job=request.get_nowait();z={'endstate':np.zeros((1,9,3,5),'f4'),'target':np.full((1,3,3,5),.5,'f4'),'cost':np.ones((1,3,5),'f4'),'score':np.full((1,3,5),.99,'f4'),'time':np.full((1,3,5),.5,'f4')};z['target'][:,2]=5
                response[job['source']].put({'key':job['key'],'slot':job['slot'],'fingerprint':job['fingerprint'],'input_digest':job['input_digest'],'cycle':job['cycle'],'outputs':z,'h2d_ms':0.,'forward_ms':0.,'service_wall_ms':0.,'queue_ms':0.})
            time.sleep(.0005)
        stop.set()
    finally:
        for e in engines:e['close']()
        publisher.destroy_node();rclpy.try_shutdown()
        for h in local.values():h.close()
        for h in handles.values():h.close();h.unlink()
    results=[]
    for source in range(3):
        r=root/f'agent_{source}';policies=[json.loads(s) for s in (r/'policies.jsonl').read_text().splitlines()];commands=[json.loads(s)for s in (r/'commands.jsonl').read_text().splitlines()]
        assert len(policies)>10 and len(commands)>30,(source,len(policies),len(commands))
        assert all(c['key'][0]=='synthetic-regression-only' and c['key'][3]==f'drone_{source}' for c in commands)
        times=[c['command_stamp_ns'] for c in commands];results.append({'source':source,'policies':len(policies),'commands':len(commands),'mean_control_interval_ms':float(np.mean(np.diff(times)))/1e6})
    (root/'smoke.json').write_text(json.dumps({'status':'PASS','real_visual_evidence':False,'sources':results},indent=2)+'\n');print(results)
if __name__=='__main__':main()
