# D0 验证报告

## 最终结果

| 检查 | 结果 | 证据/口径 |
|---|---|---|
| pytest | 23 passed，0 failed，0 skipped | `logs/pytest.xml`；18 单元项、5 原始 NMS 回归项 |
| 官方身份 | 通过 | clean HEAD、权重 Git blob/SHA-256、标准发布 zip、177 个场景文件及无额外文件 |
| 原版编译 | 6/6 包通过 | Controller 5 包，UnityConnector 1 包；外部构建日志 |
| 依赖 | 通过 | 最终 pip check / rosdep check / ros2 doctor，配置和导入锁 |
| GPU 冒烟 | 通过 | 原权重 30 次 CUDA forward，五输出形状正确且有限；不是闭环成绩 |
| 正式记录 | 3/3 通过 | 900、900、1,499 个有效策略帧；原始总回调 3,300 |
| 同输入 A/B | 通过 | 300 回调、299 次策略输出；五输出/NMS 一致，370 命令字节一致 |
| Unity 复位 | 通过 | 目标与机位跳变、程序状态清零；独立评价器只观察 |
| 短遮挡 | 通过 | 固定横移，203–226 帧树干遮挡、未接受观测并恢复；图/视频可复核 |
| 审查包 | 通过 | 100 个真实完整 NPZ、内部摘要/有限值，外部大小和摘要；非完整回合 |

正式记录校验结果分别见 `metrics/official_*_validation.json`；逐帧和评价原始分项见
`metrics/frames.csv`、`metrics/tracking_accepted.csv`。发布前另执行材料审计和白名单审查，
发布后只做远端 SHA、制品下载与摘要复核，结果写入推送后回执。

## 命令

```bash
python3 -m pytest -q --junitxml=delivery/D0/logs/pytest.xml
python -m experiments.baseline_probe smoke --repo "$D0_BASELINE" --out NEW_DIR --device cuda --iterations 30
python -m experiments.baseline_probe validate --recording "$D0_RUNTIME/official_take01"
python -m experiments.baseline_probe validate --recording "$D0_RUNTIME/official_respawn"
python -m experiments.baseline_probe validate --recording "$D0_RUNTIME/official_sweep"
python -m experiments.baseline_ab --repo "$D0_BASELINE" --recording "$D0_RUNTIME/historical_asset_probe_v2" --out NEW_DIR --max-frames 300
python -m experiments.baseline_review verify --archive delivery/D0/samples/d0_review_100.tar.xz
python -m experiments.artifacts verify --stage-dir delivery/D0
(cd delivery/D0 && sha256sum --check SHA256SUMS)
```

GPU、ROS、相机和闭环检查均实际执行，没有用 skip 计为通过。CPU 测试通过不代替上述硬件/运行检查。
pytest 入口限制为 `tests/`，未把原版 `test_yopo_ros.py` 误导入通用单测。

## 失败与修复记录

1. 沙箱内 NVIDIA 不可见；宿主机执行确认驱动/GPU 正常，复用已有 CUDA 环境。
2. 下载先超时、后限流；失败分段包删除，最终 GitHub CLI 完整包通过固定摘要，未拼接失败内容。
3. exFAT 不支持构建 symlink，现有 ext4 挂载区又是只读。恢复构建后，以解引用复制迁移至外盘
   同名目录；ROS 消息/桥导入和真实闭环重新核验通过。复现时在 exFAT 采用普通 install。
4. 共享环境的 PyNaCl 缺 cffi；仅在任务独立 overlay 加入 cffi 1.17.1/pycparser 2.22，最终依赖检查通过。
5. 首轮无界记录被中断于帧内，验证器正确拒绝，保留失败报告，未把 1,558 帧部分结果列为通过会话。
6. 初版回调内 shutdown 阻塞；改为完成帧后退出执行器、在回调外关闭 ROS，增加回归并通过实际有界录制。
   挂起旧进程另行清理。正式三段会话均有 `session_end clean=true`。
7. 120 帧 A/B 片段未触发命令，覆盖不足；工具增加零命令拒绝，扩大到 300 回调并比较 370 条命令通过。

控制启动会话最终接收 SIGTERM（143）；该退出码不伪装成 0。三段正式采集各自正常完成，
原始日志保留。Unity/桥接与旧挂起探针在材料完成后停止，交付不依赖后台仿真。

## 结论边界

- 通过的是原版身份、可运行性、诊断等价性及 D0 证据闭环；没有多机、H1/H2 或安全层结论。
- 记录器有明显开销；实际回调统计包含 IO，原版 forward 与固定输入 A/B 分列。
- 水平误差只覆盖时间匹配且已接受的观测；未做三维高度语义校准、置信区间或多种子检验。
- 首段 P95 大误差作为基线失败保留；树干遮挡仅依据有画面和轨迹支持的横移片段。
- 审查包是无损抽样；完整状态化回放使用外盘原始会话，不能从稀疏样本冒称完整回合重放。
