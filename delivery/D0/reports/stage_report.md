# D0 原版单机基线与隔离实施

日期：2026-12-13（Asia/Shanghai）。阶段验收通过，提交前状态为 `READY_TO_PUSH`；
远端交付是否成功以推送后回执为准。本文件不预填新提交 SHA。

## 身份与改动

- 父提交/官方基线：`d313f8610195dc986caceff7a3616f63d7e6f31f`。
- 唯一交付仓库：`https://github.com/zhangwenxuan869-art/YOPO-Tracker.git`。
- 分支：`feature/multi-uav-cooperative-tracking`；upstream 只读。
- 保留原始工作目录，另建研究 checkout。用户三个本机项目和外盘同名目录只做盘点。
- 新增只读诊断、记录校验、固定输入 A/B、目标脚本、报告/视频生成、审查包与材料摘要工具。
- 网络、权重、解码、NMS/EKF、控制器和场景文件保持原始内容；未训练、未进入 D1。

官方权重为 45,285,249 字节，Git blob `f6f4da7cea3958c77f35e10e86fe2cdcc494a42e`，
SHA-256 `a625490468cb8734867e51d2af2be68a8182bcbbbb1e0401b1d2a32e6ccd5f7f`。
标准仿真 zip 为 318,122,642 字节，SHA-256
`b39ffdaabdc0f9c94bc245b73254bf34229882cbffccca7c3febbab83db8eec1`。
下载经历超时/限流，最终通过 `gh release download` 完整取得并校验。现有仿真目录
177/177 文件逐字节一致，无额外文件，见[逐文件证据](../configs/official_release_comparison.json)。
初期名为 historical 的记录据此追认平台身份，原始文件未改写。

## 实际环境与证据

复用 Ubuntu 22.04、ROS 2 Humble、Python 3.10、PyTorch 2.4.1+cu118 和 RTX 3050
Laptop 4 GB。沙箱内不能访问 GPU，宿主机提权执行已验证 CUDA。原版控制链 5 个包及
Unity 桥 1 个包均独立构建并运行成功；未覆盖成 Jazzy。共享环境缺少 cffi 的问题只在
本任务外盘 overlay 补齐，最终 `pip check`、`rosdep check`、`ros2 doctor --report` 均通过。
版本锁见[环境与历史指纹](../configs/environment_and_history.json)。

| 正式记录 | 有效五输出帧 | 已发布命令 | 复位 | 证据 |
|---|---:|---:|---:|---|
| official_take01 | 900 | 847 | 1 | 静止、固定直行/转弯目标与实际路线 |
| official_respawn | 900 | 1,669 | 1 | Unity 完整复位前后真值及程序状态 |
| official_sweep | 1,499 | 2,823 | 1 | 固定横移、树干遮挡与恢复 |

共 3,300 次回调、3,299 帧有效五输出；一次回调因等待里程计正确跳过推理。
全部会话正常结束，逐帧摘要、形状、有限值、NMS 一次调用、命令和复位 epoch 校验通过。
完整原始输入包括序列化 RGB/深度/里程计、预处理张量、PVA、五输出、NMS 前后滤波状态、
选择结果、控制消息与时间。真值只进入独立评价进程。

Unity 完整复位由用户点击触发，独立观察器未发送控制：人物从约 `(74.16,-35.29)` 回到
`(50,-50)`，无人机从约 `(71.88,-38.67)` 回到 `(45,-50,2)`，规划器清空轨迹和目标状态。
横移记录 203–226 帧为树干遮挡并伴随约 **0.931 s 未接受观测**，随后恢复。
这不是将所有低分片段自动标成遮挡；另一段视场/检测失锁保留为未确认对照。

![树干遮挡前后真实 RGB](../figures/lateral_sweep_losses.png)

## 等价性、开销与跟踪口径

固定相同真实输入及事件时钟，交替运行两个独立原 ROS 节点。300 次回调中有 299 次推理；
五输出和 NMS 无差异，370 条固定时钟下的控制消息逐字节一致。
原回调 P50/P95 为 5.204/7.177 ms，记录后为 13.458/16.085 ms。记录器增加复制、
同步、散列和磁盘 IO；不能把其延迟当原版推理耗时，亦不代表桥接端到端吞吐。
纯零输入 GPU forward 冒烟 P50/P95 为 2.217/3.692 ms，单列为合成输入检查。

只对已接受检测，按 RGB 捕获时刻匹配 50 ms 内目标真值，排除复位前后 100 ms，报告水平
误差，不声称三维标定完成。三段 P95 分别为 **7.891 / 0.343 / 0.434 m**。
首段保留明显长尾失败，未用删帧或阈值调整掩盖。原始分项见
[run_summary.json](../metrics/run_summary.json)、[tracking_accepted.csv](../metrics/tracking_accepted.csv)。
这些是 D0 基线描述，不是协同定位/规划收益、安全保证或正式多种子结论。

## 材料与停止点

- [23 项测试及集成结果](test_report.md)、[复现命令](../reproducibility/run_instructions.md)。
- [实际 XY 轨迹](../figures/actual_xy_paths.png)、[记录器开销](../figures/recorder_ab.png)。
- [代表传感器片段](../videos/representative_sensor.mp4)、[遮挡/恢复片段](../videos/tree_occlusion_sensor.mp4)。
- [100 组无损审查包](../samples/d0_review_100.tar.xz)：40,714,388 字节，SHA-256
  `60bec3c76b11d2509d77c2dccb9fda2b2e61ba46a90747909ede9ae526ac91cb`。
- [历史成果盘点](history_inventory.md)、[材料清单](../artifacts.json)、[SHA256SUMS](../SHA256SUMS)。

审查包保留原 NPZ 字节及完整事件/评价日志，是 100 帧抽样，不是完整状态化回合回放。
完整原始会话、构建和缓存保留在外盘同名项目目录，公开仓库仅放精简证据。
三维相机校准、无 ROS 适配器、三机测试、联合算法均仍属后续阶段。
研究分支推送和附件远端复核后立即停止 D0，等待用户下一步指令。
