# D0 补验与 D1 复现

在研究checkout根执行。原网络及权重必须来自固定干净提交`d313f8610195dc986caceff7a3616f63d7e6f31f`，下例`BASE`为独立baseline checkout。`verify_baseline`会拒绝非干净版本或错误权重。旧D0输入校验固定读取`f601f2d4...:delivery/TASK_STATE.json`，不随当前D1任务状态漂移。

本机复用Ubuntu22.04、ROS Humble和既有Python3.10 CUDA环境；PyBullet3.2.7仅安装到D1隔离目录。精确版本见`configs/environment.json`。元数据抽取额外使用隔离UnityPy1.20.26与Mono/Cecil，不升级原科学环境。无需部署、训练或进入D2。

```bash
source '/media/wenxuan/SANDISK SSD/YOPO-tracker/D1-runtime/env.sh'
BASE='/home/wenxuan/YOPO-tracker/YOPO-Tracker'
OLD='/home/wenxuan/YOPO-tracker/.d0-runtime'
# OUT选择新的外盘目录；每次输出不得覆盖旧试验。
OUT='/media/wenxuan/SANDISK SSD/YOPO-tracker/D1-review-rerun'
mkdir "$OUT"
"$D0_PYTHON" -m pytest -q --junitxml="$OUT/pytest.xml"
"$D0_PYTHON" -m experiments.artifacts verify --stage-dir delivery/D0
"$D0_PYTHON" -m experiments.artifacts verify --stage-dir delivery/D1
"$D0_PYTHON" -m experiments.d0_reaudit.full --repo . --runtime "$OLD" --out "$OUT/full"
"$D0_PYTHON" -m experiments.d1_validate --old-runtime "$OLD" --out "$OUT/d1"
mkdir "$OUT/callback"
tar -xJf delivery/D1/samples/complete_callback_replay.tar.xz -C "$OUT/callback"
"$D0_PYTHON" -m experiments.d0_reaudit.verify_packages --packages delivery/D1/samples --extracted-trace "$OUT/callback" --out "$OUT/packages.json"
"$D0_PYTHON" -m experiments.d0_reaudit.replay --repo "$BASE" --trace "$OUT/callback/policy" --out "$OUT/replay.json"
```

还可从同一个解压包提取真实相机声明：

```bash
"$D0_PYTHON" -m experiments.d0_reaudit.inspect_sensor_geometry --session "$OUT/callback" --out "$OUT/sensor_geometry.json"
```

下载者不必拥有旧全部NPZ即可复核交付包和主段完整回调；`full`和全3299帧适配器回归需要外盘旧完整数据。四个旧/回调包和三个距离包均可通过`verify_archive`逐成员检查，先校验`SHA256SUMS`再解压，不解压任何未知来源额外文件。源码中所有NPZ用`allow_pickle=False`。

```bash
mkdir "$OUT/distance"
for pack in delivery/D1/samples/distance_*.tar.xz; do
  tar -xJf "$pack" -C "$OUT/distance"
done
"$D0_PYTHON" -m experiments.d0_reaudit.distance_report --runtime "$OUT/distance" --out "$OUT/distance_report"
# 与metrics/distance_frames.csv及distance_summary.json应逐字节相同。
```

主段完整GT复核见`verify_packages`。独立原始评价流中的531对严格同步与120真实GPU前向复算：

```bash
"$D0_PYTHON" -m experiments.d0_reaudit.analyze_trace --session "$D1_RUNTIME/clean_frame_clock_06" --repo "$BASE" --out "$OUT/trace_analysis" --forward-checks 120
```

此命令读取本机完整evaluation流；交付包精简evaluation删除重复图像，不能直接用于该命令。`replay`使用原ROS方法+已录五输出检查完整状态/命令，真实GPU前向为单独证据，不能将两者混称为每帧都重新推理。

Unity变体可从原发布包重建，只在新副本修改连接字节和SDK时钟映射。Mono/Cecil工具链路径可替换为本机同版本，禁止覆盖官方player：

```bash
MONO_ROOT='/media/wenxuan/YOPO_TRACKERS/deploy-current/toolchain/mono/root/usr'
"$D0_PYTHON" -m experiments.d0_reaudit.prepare_runtime \
  --official-player-dir "$OLD/assets/official_release/YOPO-Tracker-Simulator" \
  --out "$OUT/unity_frame_clock" --mono-root "$MONO_ROOT" \
  --cecil "$MONO_ROOT/lib/mono/gac/Mono.Cecil/0.11.0.0__0738eb9f132ed756/Mono.Cecil.dll"
# 比较variant_manifest.json与configs/runtime_reproduced_manifest.json。
"$D0_PYTHON" -m experiments.d0_reaudit.run_capture --repo "$BASE" --runtime "$D1_RUNTIME" \
  --out "$OUT/new_capture" --unity-player "$OUT/unity_frame_clock/Tracker.x86_64" \
  --motion --max-frames 300
```

采集使用隔离ROS域95及本机TCP10000，先确保无其他本任务仿真占用。驱动文件记录实际事件，实时调度与IO不会保证新闭环逐帧相同；确定性比较使用已录时序的跨进程replay。距离补验使用`run_capture --distance-shadow --tracker-x`分别48/45/40/35/30/25，max-frames45；只监听模型不发布飞行命令。旧SDK对照用自动连接副本，新时钟用显式player参数。

序列化监督高度可用`inspect_labels --data <原Tracker_Data> --metadata-python <隔离UnityPy目录> --out <新文件>`重查。元数据里Main Camera非RGB sensor，请勿据其声称完成Unity传感器内参标定。新参数、时钟变体和旧E0必须分别标识。

构建交付索引：`python -m experiments.artifacts create --stage-dir delivery/D1`，之后verify。交付状态在`delivery/TASK_STATE.json`；远端SHA及下载校验回执保存在仓库外，避免在提交中自引用提交SHA。验证远端后停止，后续工作必须等待用户审查。
