# D2 与 D1 修复的复现入口

本阶段只运行 D2。原版基线固定为 `d313f8610195dc986caceff7a3616f63d7e6f31f`，研究分支父提交为 `d3769b6442339d77e355c9946ad0f359a2545d70`。研究 checkout 需要完整 Git 历史，至少包含 D1 父提交供比较器回归读取。需要本机完整原始数据的命令和只需要 GitHub 审查包的命令分开列出。所有 OUT 必须是新的外盘目录，禁止覆盖历史。

## 本机完整复跑

在研究 checkout 根目录执行。本机复用 Ubuntu 22.04、ROS Humble、Python 3.10 / Torch 2.4.1 CUDA 11.8 环境，所有架构 GPU FP32、TF32 关闭。精确依赖、时钟变体和物理相机参数见 configs。`LD_PRELOAD` 的已有兼容库仅修复 PyTorch approximate-profiler-clock 校准采样，不改变源戳、墙钟计时或网络计算；对应 C++ 源码位于 experiments/d2/torch_clock_compat.cpp。初始 200 次 GPU 前向预热与后续 200 个真实数据周期预热均不计入稳定周期。

```bash
BASE='/home/wenxuan/YOPO-tracker/YOPO-Tracker'
RUNTIME='/media/wenxuan/SANDISK SSD/YOPO-tracker/D2-runtime'
source "$RUNTIME/env.sh"
# 保持本机所有模型、渲染、CPU后处理顺序隔离；不要同时运行其他GPU实验。
OUT='/media/wenxuan/SANDISK SSD/YOPO-tracker/D2-rerun'
"$D0_PYTHON" -m experiments.d2.protocol --runtime "$RUNTIME" --repo "$BASE" \
  --out "$OUT/live" --modes S3 S1 B3 P3 --repeat 5 --seconds 220 --stability
"$D0_PYTHON" -m experiments.d2.offline_protocol --runtime "$RUNTIME" --repo "$BASE" \
  --live-protocol "$OUT/live" --out "$OUT/offline" \
  --d1-session "$D1_RUNTIME/clean_frame_clock_06"
"$D0_PYTHON" -m experiments.d2.audit --protocol "$OUT/live" --offline "$OUT/offline" \
  --out "$OUT/evidence_audit"
"$D0_PYTHON" -m experiments.d2.package --runtime "$RUNTIME" --protocol "$OUT/live" \
  --offline "$OUT/offline" --out "$OUT/review_packages"
```

正式闭环最少约 105 分钟，另加启动清理；离线渲染、固定输入和回归还需额外时间。每种架构 5 次 220 秒，周期 0–199 预热、200–2199 为 2,000 个固定名义稳定统计周期。缺调度、缺输入、拒绝、无新轨迹也保留在分母。30 分钟段为独立实例并记录真实失败阶段，不能把进程存活当作跟踪成功。需要显式复位和错误回包时另起新目录运行：

```bash
"$D0_PYTHON" -m experiments.d2.live --runtime "$RUNTIME" --repo "$BASE" \
  --out "$OUT/fault_and_reset" --mode S3 --seconds 65 --viewer-off \
  --reset-tests --fault-tests --trace-seconds 30
```

SDK `/respawn` 是 Unity 发出的发布话题，不能用向它发 ROS Bool 证明人物在 Unity 中复位。正确场景驱动使用 `character_0/set_pose`、各原生动力学的独立复位话题、以及显式的公共世界轮次和各机局部代次。早期静态探针名为 global_respawn 的段只发了旧 Bool，不作为完整复位证据。故障包保留了已修正的独立/全局复位与在途结果证据。

四模式固定输入的每轮顺序预先平衡；同一组原始 RGB-D、捕获位姿和私有历史被重复使用。原始不同三源样本数和循环边界写在 dataset/manifest.json、groups.json 及各模式 summary 中。循环不算新的在线曝光。此基准测推理/IPC 与固定单步解码核验，不替代三私有状态的连续原回调重放，也不是实时闭环吞吐。verify 阶段双算参考和实际解码，不能把其 total_replay_ms 当实际部署的纯规划耗时。

## 在新目录重建运行副本

使用 D0 固定官方发布包；不要改动原版 player。下列命令只准备文件，不会启动仿真。Mono/Cecil 路径可换为同版本实际安装位置。

```bash
NEW='/media/wenxuan/SANDISK SSD/YOPO-tracker/D2-rebuild'
MONO_ROOT='/media/wenxuan/YOPO_TRACKERS/deploy-current/toolchain/mono/root/usr'
CECL="$MONO_ROOT/lib/mono/gac/Mono.Cecil/0.11.0.0__0738eb9f132ed756/Mono.Cecil.dll"
"$D0_PYTHON" -m experiments.d2.bootstrap \
  --official-player-dir '/home/wenxuan/YOPO-tracker/.d0-runtime/assets/official_release/YOPO-Tracker-Simulator' \
  --out "$NEW" --mono-root "$MONO_ROOT" --cecil "$CECL"
colcon --log-base "$NEW/controller/log" build --base-paths "$NEW/controller/source/src" \
  --build-base "$NEW/controller/build" --install-base "$NEW/controller/install" \
  --packages-up-to so3_control so3_quadrotor_simulator --parallel-workers 2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source "$NEW/controller/install/local_setup.bash"
export D2_RUNTIME="$NEW"
ros2 pkg prefix so3_control
# 输出必须指向 NEW/controller/install/so3_control，而不是旧 baseline overlay。
```

复用 ROS/Torch/桥依赖与 env 中 localhost DDS 配置，将 ROS_LOG_DIR、XDG_CACHE_HOME、CUDA_CACHE_PATH、MPLCONFIGDIR 改到 NEW 下的新目录；确认 TCP10000 无别的 Unity 实例。bridge 为 localhost，ROS 域 96、无 multicast、仅127.0.0.1 peer；原生控制器 is_simulation=True，所有 MAVROS 端点重映射到仿真专用无连接命名空间。`native_audit` 逐文件核对仅两处观测补丁，`geometry_audit` 检查静态探针，纯渲染的 `render_attitude_audit` 检查旋转安装关系。软件源时钟不等于独立的硬件曝光测量。

## 只用 GitHub 审查材料

先下载本提交的 SHA256SUMS、artifacts.json 及所需 samples 分包，校验整包 SHA，再在新目录安全解压，禁止链接、绝对路径或含 `..` 的成员。每个 tar 的 manifest.json 包含成员字节数和摘要，可通过已有的 verify_archive 单独核验：

```bash
"$D0_PYTHON" -c 'from experiments.d0_reaudit.package import verify_archive; import sys; print(verify_archive(sys.argv[1]))' \
  delivery/D2/samples/continuous_callback_drone_0.tar.xz
"$D0_PYTHON" -m experiments.artifacts verify --stage-dir delivery/D2
```

将连续前缀包解到 NEW_REVIEW 后，目录为 agent_i/callback_trace，并包含 policies.jsonl 供核验已采用的 NMS 格点。完整旧参考与本地计算的 pending candidate 随原回调顺序演进；拒绝时仅恢复该次在本机计算的事务快照，不载入录制的逐帧模型状态。记录的时钟和显式外部适配器输入仍作为回放输入。

```bash
"$D0_PYTHON" -m experiments.d2.replay --repo "$BASE" \
  --trace "$NEW_REVIEW/agent_0/callback_trace" --out "$NEW_REVIEW/replay_0.json"
"$D0_PYTHON" -m experiments.d2.replay --repo "$BASE" --forward single \
  --trace "$NEW_REVIEW/agent_0/callback_trace" --out "$NEW_REVIEW/gpu_replay_0.json"
# drone_1 / drone_2 同样执行。
```

本次只执行并通过 single 的三机实际GPU连续重放；batch的连续等价与批次换序准入因原始输出容差失败而延期，CLI存在不代表已执行。recorded 模式要求实际命令逐字节相等；single/batch 模式实际重算 GPU 五输出并使用当前回调产生的自身状态特征，按固定 FP32 容差核对所有可录状态与命令，离散标记和已采用 NMS 索引必须相同。batch 需要 --dataset，使用真实不同来源伙伴输入并轮换行序；这些伙伴是离线数值独立性测试，不声称与当前前缀同时曝光。GPU 强制开启，无静默 CPU 回退。

完整固定基准输入组（真实数量见 manifest，上限 2,200）和全部长段像素保存在本机外盘。GitHub 提供批次换序测试涉及的全部原始组、连续前缀、固定规则抽样、完整源事件索引、全部性能分项及摘要；不是全部长段像素的镜像。公开子集可以核验数值/绑定和重放逻辑；要逐项复算本机完整基准，需按 groups.json 和原始策略索引读取本机全量原帧，不能声称仅凭缩减子集复现完整计时分布。

本阶段没有融合、队友引导、联合选轨或训练。远端逐文件/压缩包核验后，只写仓库外回执并停止，不能调用 D3。

## 已知B3失败的严格复跑

默认 offline_protocol 会在首轮B3原容差失败后停止，这是预期的拒绝结果。先用 numeric_diagnostic 对同一 dataset 与首轮S1/reference 独立诊断；若只归档失败模式的重复数据，可在新输出目录使用 --preparation-root <已完成准备的旧输出> --batch-diagnostic <同数据集diagnostic.json>。该参数不放宽数值门槛、不准入B3，且会延期其下游等价验收。诊断数据摘要必须与实际数据集一致，不能给新拍数据套用旧诊断。

预载输入使用可释放的6.49GB共享内存，准备开销和固定缓存单独列出。至少预留3GiB可用RAM，消费者不能删除所有者的缓存；缓存元数据为运行证据，结束后的临时段名称不再可访问。帧数据准备、校验和磁盘读取均不计入推理窗口。
