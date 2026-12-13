"""Predeclared target commands; no target truth read by this process."""
import argparse,time,json
from pathlib import Path

def main():
    p=argparse.ArgumentParser();p.add_argument("--out",required=True);p.add_argument("--seconds",type=float,default=12)
    args=p.parse_args()
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Bool
    from geometry_msgs.msg import Vector3
    rclpy.init();node=Node("d0_supplement_fixed_target_script")
    reset=node.create_publisher(Bool,"/respawn",10)
    goal=node.create_publisher(Vector3,"/character_0/nav_goal",10)
    schedule=[(3.0,"reset",None),(6.0,"straight",[55.,-50.,0.]),(10.0,"turn",[55.,-47.,0.])]
    f=Path(args.out).open("x",buffering=1)
    f.write(json.dumps({"kind":"script_start","argv":vars(args),"schedule":schedule})+"\n")
    t0=time.monotonic();done=set()
    try:
        while time.monotonic()-t0<args.seconds:
            rclpy.spin_once(node,timeout_sec=.02)
            for t,name,value in schedule:
                if time.monotonic()-t0<t or name in done:continue
                if name=="reset":reset.publish(Bool(data=True))
                else:goal.publish(Vector3(x=value[0],y=value[1],z=value[2]))
                f.write(json.dumps({"kind":"action","wall_ns":time.time_ns(),"name":name,"value":value})+"\n")
                done.add(name)
        f.write(json.dumps({"kind":"script_end","completed":sorted(done)})+"\n")
        return int(len(done)!=len(schedule))
    finally:f.close();node.destroy_node();rclpy.try_shutdown()

if __name__=="__main__":raise SystemExit(main())
