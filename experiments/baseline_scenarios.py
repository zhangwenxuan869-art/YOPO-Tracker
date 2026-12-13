"""D0 target command/evaluation process. Ground truth never enters the planner.

This probes ROS reset only. A Unity character Respawn and verified occlusion still
need separate evidence. Actual odometry is recorded; command labels are not proof
that the target followed a straight path or became occluded.
"""
import argparse
import json
from pathlib import Path
import time


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, help="new evaluation JSONL file")
    parser.add_argument("--seconds", type=float, default=19)
    parser.add_argument("--initial-delay", type=float, default=0,
                        help="record truth before anchoring the route, e.g. while clicking Unity Respawn")
    parser.add_argument("--observe-only", action="store_true", help="record truth without sending commands")
    parser.add_argument("--lateral-sweep", action="store_true",
                        help="slow stop/go lateral goals for visual tree-occlusion inspection")
    args = parser.parse_args(argv)
    if args.initial_delay < 0 or args.seconds < args.initial_delay + 12:
        parser.error("--seconds must cover initial-delay + 12 seconds")
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Vector3
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Bool

    stream = Path(args.out).open("x", buffering=1)
    rclpy.init()
    node = Node("d0_evaluation_and_target_script")
    last = {}

    def emit(value):
        stream.write(json.dumps({"wall_ns": time.time_ns(), **value}) + "\n")

    def odom(name):
        def callback(msg):
            p, v = msg.pose.pose.position, msg.twist.twist.linear
            last[name] = [p.x, p.y, p.z]
            emit({"kind": name, "stamp": [msg.header.stamp.sec, msg.header.stamp.nanosec],
                  "position": [p.x, p.y, p.z], "velocity": [v.x, v.y, v.z]})
        return callback

    node.create_subscription(Odometry, "/character_0/odom", odom("target_truth"), 10)
    node.create_subscription(Odometry, "/drone_0/odom", odom("drone_truth"), 10)
    goal = node.create_publisher(Vector3, "/character_0/nav_goal", 10)
    reset = node.create_publisher(Bool, "/respawn", 10)
    actions, anchor = set(), None
    schedule = [(2, "reset", None), (5, "straight_goal", [8, 0]), (11, "turn_goal", [8, 5])]
    if args.lateral_sweep:
        if args.seconds < args.initial_delay + 28:
            parser.error("lateral sweep needs initial-delay + 28 seconds")
        schedule = [(2, "reset", None)] + [
            (4 + 2 * i, f"lateral_goal_{i}", [0, y])
            for i, y in enumerate((1, 2, 3, 2, 1, 0, -1, -2, -3, -2, -1, 0))]
    start = time.monotonic()
    emit({"kind": "schedule", "seconds": args.seconds,
          "initial_delay": args.initial_delay, "actions": schedule,
          "observe_only": args.observe_only})
    try:
        while time.monotonic() - start < args.seconds:
            rclpy.spin_once(node, timeout_sec=0.02)
            elapsed = time.monotonic() - start
            if anchor is None and elapsed >= args.initial_delay and "target_truth" in last:
                anchor = last["target_truth"][:]
                emit({"kind": "anchor", "position": anchor})
            for when, key, offset in schedule:
                if args.observe_only or elapsed < when + args.initial_delay or key in actions or anchor is None:
                    continue
                actions.add(key)
                if key == "reset":
                    reset.publish(Bool(data=True))
                    payload = True
                else:
                    payload = [anchor[0] + offset[0], anchor[1] + offset[1], 0.0]
                    goal.publish(Vector3(x=payload[0], y=payload[1], z=payload[2]))
                emit({"kind": "script", "action": key, "payload": payload})
        emit({"kind": "evaluation_end", "actions_sent": sorted(actions)})
        return int(not args.observe_only and len(actions) != len(schedule))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        stream.close()


if __name__ == "__main__":
    raise SystemExit(main())
