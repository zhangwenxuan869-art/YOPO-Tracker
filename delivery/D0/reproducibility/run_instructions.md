# D0 复现

## 目录和平台

实际验证平台：Ubuntu 22.04 x86_64、ROS 2 Humble、Python 3.10.12、RTX 3050 Laptop
4 GB、驱动 580.196.07、PyTorch 2.4.1+cu118、NumPy 1.26.4、SciPy 1.10.1、OpenCV 4.5.4。
完整 Python/系统包锁在 `../configs/`。这是实际验证平台，不声称 Jazzy/其他 GPU 已验收。

```bash
export D0_BASELINE=/home/wenxuan/YOPO-tracker/YOPO-Tracker
export D0_RESEARCH=/home/wenxuan/YOPO-tracker/YOPO-Tracker-Coop
# 逻辑路径链接到外盘 SANDISK SSD/YOPO-tracker/D0-runtime。
export D0_RUNTIME=/home/wenxuan/YOPO-tracker/.d0-runtime
export D0_PYTHON=/media/wenxuan/YOPO_TRACKERS/venv/bin/python
```

本机原 checkout 保持 clean 且 HEAD 固定。研究 checkout 独立于基线；大型文件与研究
checkout 物理存放在外盘同名项目目录，通过本机路径链接访问。不要覆盖任何已有 HIST 目录。
新机器先新建两个干净 checkout：官方 baseline 固定上述 SHA，研究 checkout 取交付分支。
需要本机已有运行环境，或按版本锁另建匹配 ROS Python ABI 的独立环境，不能接入 Python 3.9。

## 构建与环境

本轮最初从干净源码在独立目录 `colcon build --symlink-install`，Controller 约 1m43s、
桥约32s。迁移发现 exFAT 不支持 symlink，现存构建采用解引用复制并通过导入/闭环核验。
新建 exFAT 构建建议普通 install，以下输出目录必须为新的空目录；不要改写锁定构建。

```bash
source /opt/ros/humble/setup.bash
rosdep check --from-paths "$D0_BASELINE/Controller/src" "$D0_BASELINE/UnityConnector/src" --ignore-src
colcon --log-base "$D0_RUNTIME/rebuild/controller/log" build \
  --base-paths "$D0_BASELINE/Controller/src" \
  --build-base "$D0_RUNTIME/rebuild/controller/build" \
  --install-base "$D0_RUNTIME/rebuild/controller/install" --parallel-workers 2
colcon --log-base "$D0_RUNTIME/rebuild/bridge/log" build \
  --base-paths "$D0_BASELINE/UnityConnector/src" \
  --build-base "$D0_RUNTIME/rebuild/bridge/build" \
  --install-base "$D0_RUNTIME/rebuild/bridge/install"
```

本轮实际运行使用原 `controller/install`、`bridge/install`。使用新构建时改成相应 rebuild 路径。
每个终端设置：

```bash
source /opt/ros/humble/setup.bash
source "$D0_RUNTIME/controller/install/setup.bash"
source "$D0_RUNTIME/bridge/install/setup.bash"
export PYTHONPATH="$D0_RUNTIME/python-overlay:/media/wenxuan/YOPO_TRACKERS/python:/media/wenxuan/YOPO_TRACKERS/shared-python${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
export ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR="$D0_RUNTIME/logs/ros"
export XDG_CACHE_HOME="$D0_RUNTIME/cache"
export CUDA_CACHE_PATH="$D0_RUNTIME/cache/cuda"
export MPLCONFIGDIR="$D0_RUNTIME/cache/matplotlib"
export OMP_NUM_THREADS=2 MKL_NUM_THREADS=2
```

本轮仅在新的 `python-overlay` 补齐 cffi 1.17.1、pycparser 2.22，未修改共享环境。
首次缺这两个包时可对新 overlay 执行：

```bash
"$D0_PYTHON" -m pip install --no-cache-dir --no-deps \
  --target "$D0_RUNTIME/python-overlay" cffi==1.17.1 pycparser==2.22
"$D0_PYTHON" -m pip check
"$D0_PYTHON" -c 'import rclpy,torch,cv2,message_filters,quadrotor_msgs.msg; print(torch.__version__,torch.cuda.is_available())'
```

GPU 和图形显示须在能访问宿主机设备的执行环境中运行。本机沙箱内报告 NVIDIA 不可用，
宿主机执行通过；不是改装或卸载驱动。原官方 requirements 的 Jazzy/Python3.12 提示未被修改。

## 资产

```bash
git -C "$D0_BASELINE" rev-parse HEAD
git -C "$D0_BASELINE" hash-object YOPO/saved/YOPO_1/epoch50.pth
gh release download v0.1.0-alpha --repo TJU-Aerial-Robotics/YOPO-Tracker \
  --pattern YOPO-Tracker-Simulator.zip --output "$D0_RUNTIME/assets/YOPO-Tracker-Simulator.gh.zip"
sha256sum "$D0_RUNTIME/assets/YOPO-Tracker-Simulator.gh.zip"
```

已经存在时只校验，不覆盖。标准包 SHA-256 必须为
`b39ffdaabdc0f9c94bc245b73254bf34229882cbffccca7c3febbab83db8eec1`，大小318,122,642字节。
权重 blob 必须为 `f6f4da7cea3958c77f35e10e86fe2cdcc494a42e`。不要使用 FPS/多机变体的同名模型或场景。
本轮已校验旧标准目录与发布包全部177文件一致，无额外文件，所以实际渲染程序可只读复用。

## 原版单机

三个独立终端依次运行控制器、桥、标准 Unity：

```bash
ros2 launch so3_quadrotor_simulator simulator_attitude_control.launch.py
ros2 run ros_tcp_endpoint default_server_endpoint --ros-args -p ROS_IP:=127.0.0.1
"$D0_RUNTIME/assets/official_release/YOPO-Tracker-Simulator/Tracker.x86_64" \
  -screen-width 960 -screen-height 600 -screen-fullscreen 0 -logFile "$D0_RUNTIME/logs/unity_new.log"
```

在 Unity Connect，或使用已有自动连接配置并记录其资产差异。本 D0 用用户 Connect，
保持 resources.assets 原始字节。等控制器起飞、图像就绪，再在研究根目录采集。下面使用新目录名，
原正式目录只读保留。标准目标脚本不随机采样；每次记录实际锚点、目标命令和真实路径，
闭环路径不会承诺跨机器逐位相同。

```bash
cd "$D0_RESEARCH"
"$D0_PYTHON" -m experiments.baseline_probe record --repo "$D0_BASELINE" \
  --out "$D0_RUNTIME/take_new01" --max-frames 900
# 另一个终端，在记录开始后运行；复位、直行、转弯时间均入日志。
"$D0_PYTHON" -m experiments.baseline_scenarios \
  --out "$D0_RUNTIME/take_new01/evaluation.jsonl" --initial-delay 10 --seconds 29
```

完整 Unity 复位用另一会话 `--observe-only --seconds 30`，记录期间由用户点击 Respawn，
验证目标、飞机和程序均复位；ROS `/respawn` 单独测试不能替代此项。
短遮挡另一会话使用 `--lateral-sweep --seconds 30`、记录上限1500帧。它发送12个固定横移目标，
通过原场景树干产生遮挡；必须检查真实画面，不能把全部 no-hit 当作遮挡真值。
本轮两个动作脚本实际参数、每次时间与锚点随审查包的 evaluation.jsonl 保存。

```bash
"$D0_PYTHON" -m experiments.baseline_probe validate --recording "$D0_RUNTIME/take_new01"
```

记录默认不压缩，减小 IO/CPU 扰动；每900帧约1.5GB，自动限帧终止。在帧内 Ctrl+C 会产生
不完整记录并被拒绝，应保留失败证据后使用新目录重跑。

## 固定输入 A/B 与材料复核

```bash
export ROS_DOMAIN_ID=94
"$D0_PYTHON" -m experiments.baseline_ab --repo "$D0_BASELINE" \
  --recording "$D0_RUNTIME/historical_asset_probe_v2" --out "$D0_RUNTIME/ab_new01" --max-frames 300
python3 -m pytest -q
"$D0_PYTHON" -m experiments.baseline_review verify --archive delivery/D0/samples/d0_review_100.tar.xz
"$D0_PYTHON" -m experiments.artifacts verify --stage-dir delivery/D0
(cd delivery/D0 && sha256sum --check SHA256SUMS)
```

A/B 直接调用原 ROS 回调，在两个独立节点使用相同原始消息/固定事件时钟、交替顺序；
没有桥和真实执行器的队列效应。五输出容差 `atol=1e-5, rtol=1e-4`，本轮实际无差异；
NMS、状态与固定时钟下的命令必须一致。零命令覆盖不能通过。

已有完整原始会话时，报告/视频及100组审查包可重建：

```bash
"$D0_PYTHON" -m experiments.baseline_report --runtime "$D0_RUNTIME" --stage-dir NEW_STAGE_DIR
"$D0_PYTHON" -m experiments.baseline_review create --archive NEW_REVIEW.tar.xz \
  --recording "$D0_RUNTIME/official_take01" --recording "$D0_RUNTIME/official_respawn" \
  --recording "$D0_RUNTIME/official_sweep"
```

审查包保留精确NPZ字节和完整事件/评价日志，仅抽样100帧。完整状态化回合重放需要外盘
未抽样原始帧；公开审查包不作此承诺。视频为真实 RGB 帧按捕获时间戳编码的传感器片段，
代表片段每3帧取1帧，遮挡片段逐帧；不是 GUI 录屏或额外闭环。

首次构建约2分钟，正式每段30–60秒，报告/压包取决于磁盘和压缩速度；网络下载时间另计。
验证和推送回执结束后停止，只接收下一步明确指令再进入 D1。无训练任务、自动续跑或 PR 合并。
