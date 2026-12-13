"""Capture the original E0 ROS node with complete ordered callback state and clocks."""
import argparse,json,runpy,sys
from pathlib import Path
from experiments.baseline_probe import verify_baseline,sha256
from experiments.baseline_ab import official_settings
from .trace import Store,install,install_ingress,FinishCapture,make_executor

def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--repo",required=True);p.add_argument("--out",required=True)
    p.add_argument("--max-frames",type=int,default=300)
    p.add_argument("--session-config",required=True)
    args=p.parse_args(argv)
    import rclpy
    repo=Path(args.repo).resolve()
    meta={"baseline":verify_baseline(repo),"settings":official_settings(repo),"argv":sys.argv,
          "recorder_sha256":sha256(__file__),"trace_module_sha256":sha256(Path(__file__).with_name("trace.py")),
          "session_config":json.loads(Path(args.session_config).read_text()),
          "clock_semantics":{"sender_header":"unmodified Unity/ROS source stamp, not independently claimed to be exposure",
                             "arrival":"subscription callback entry plus available DDS message-info timestamps",
                             "decision":"all original time.time and node clock reads recorded in call order"}}
    store=Store(args.out,meta)
    sys.path.insert(0,str(repo/"YOPO"))
    module=runpy.run_path(str(repo/"YOPO/test_yopo_ros.py"),run_name="d0_supplement_original")
    cls=module["YopoNet"]
    restore=install(cls,store,args.max_frames);restore_ingress=install_ingress(cls,store)
    node=None;clean=False;rclpy.init()
    try:
        node=cls(official_settings(repo),str(repo/"YOPO/saved/YOPO_1/epoch50.pth"))
        restore_ingress()
        try:rclpy.spin(node,executor=make_executor())
        except FinishCapture:clean=True
    finally:
        restore_ingress();restore()
        if node:node.destroy_node()
        rclpy.try_shutdown();store.close(clean)
    return 0 if clean else 1

if __name__=="__main__":raise SystemExit(main())
