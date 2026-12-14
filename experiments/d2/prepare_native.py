"""Copy pinned native simulator/controller, add observation-only telemetry, never rebuild in place."""
import argparse, difflib, hashlib, json, shutil
from pathlib import Path


def instrument(relative, old):
    new = old
    if relative == 'so3_quadrotor_simulator/src/quadrotor_simulator_so3.cpp':
        substitutions = [
            ('#include <nav_msgs/msg/odometry.hpp>', '#include <nav_msgs/msg/odometry.hpp>\n#include <std_msgs/msg/u_int64.hpp>'),
            ('auto odom_pub = n->create_publisher<nav_msgs::msg::Odometry>("odom", 100);', 'auto odom_pub = n->create_publisher<nav_msgs::msg::Odometry>("odom", 100);\n  auto step_pub = n->create_publisher<std_msgs::msg::UInt64>("integration_steps", 10);\n  uint64_t integration_steps = 0;'),
            ('"/" + quad_name', 'quad_name'),
            ('transformStamped.child_frame_id = "odom";', 'transformStamped.child_frame_id = odom_msg.child_frame_id;'),
            ('    quad.step(dt);', '    quad.step(dt);\n    ++integration_steps;\n    if (integration_steps % 100 == 0) { std_msgs::msg::UInt64 value; value.data=integration_steps; step_pub->publish(value); }'),
        ]
    elif relative == 'so3_control/src/NetworkControl.cpp':
        substitutions = [('    position_cmd_init_ = true;\n', '    position_cmd_init_ = true;\n    static auto d2_ack = create_publisher<PositionCommand>("position_cmd_accepted", 10);\n    d2_ack->publish(*cmd);\n')]
    else:
        raise ValueError(relative)
    for before, after in substitutions:
        if before not in new:
            raise ValueError(f'pinned source anchor absent: {relative}: {before}')
        new = new.replace(before, after)
    return new


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--repo', default=str(Path(__file__).resolve().parents[2]))
    parser.add_argument('--out', required=True, help='NEW controller workspace directory; never overwrite a running build')
    args = parser.parse_args()
    root = Path(args.out)
    root.mkdir(exist_ok=False, parents=True)
    source = root / 'source'
    shutil.copytree(Path(args.repo) / 'Controller/src', source / 'src')
    files = []; patches = []
    for relative in ['so3_quadrotor_simulator/src/quadrotor_simulator_so3.cpp', 'so3_control/src/NetworkControl.cpp']:
        path = source / 'src' / relative
        old = path.read_text(); new = instrument(relative, old)
        path.write_text(new)
        patches.append(''.join(difflib.unified_diff(old.splitlines(True), new.splitlines(True), fromfile='a/' + relative, tofile='b/' + relative)))
        files.append({'path': relative, 'pinned_sha256': hashlib.sha256(old.encode()).hexdigest(), 'instrumented_sha256': hashlib.sha256(new.encode()).hexdigest()})
    (root / 'instrumentation.patch').write_text(''.join(patches))
    (root / 'provenance.json').write_text(json.dumps({'files': files, 'changes': ['unique body TF label from explicit quadrotor_name', 'publish cumulative successful quad.step count every100 steps', 'echo accepted native PositionCommand after original reset/arm/offboard guards, before original acceleration clamp'], 'dynamics_control_equations_unchanged': True, 'build': 'source /opt/ros/humble/setup.bash; colcon --log-base <out>/log build --base-paths <out>/source/src --build-base <out>/build --install-base <out>/install --packages-up-to so3_control so3_quadrotor_simulator --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF'}, indent=2) + '\n')

if __name__ == '__main__':
    main()
