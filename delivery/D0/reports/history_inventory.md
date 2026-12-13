# HIST 只读盘点

用户授权范围为三个本机目录及外盘同名目录。源码清单及逐文件摘要见
`../configs/environment_and_history.json` 的 `history`；本次未切换、重置、复制合并或训练历史项目。
已有未提交修改/删除保持原状，不能只用 HEAD 代表其完整身份。

| 来源 | 身份/入口 | 本次判断 |
|---|---|---|
| 本机 `YOPO-trackers/YOPO-Tracker` | HEAD `b1ec7b8c2309262b84f3ad78f8b54f75cdec26d2`，当前 `experiment/known-route-formation-training`；有 `run.sh triple`、`env.sh`、历史实验台账 | 已定位三机一目标、互避、队友引导、软半径对照；工作区有修改。属于带协作的历史对照，不是独立三机基线。 |
| 外盘 `YOPO-trackers` | 包含 simulator、comparison、models、logs、training | 标准名称场景177文件与本次已校验官方包完全一致。其余多机/裁剪变体不混入 D0。 |
| 本机 `YOPO-tracker多机协同规划网络尝试/YOPO-Tracker` | HEAD `d313f8610195dc986caceff7a3616f63d7e6f31f`，main；大量未跟踪协作源码、配置、tests、reviews、运行入口 | 有协同/延迟/安全契约与训练、回采历史；HEAD 本身不足以描述实现。未将其模型或算法接入 D0。 |
| 外盘同名目录 | models、retraining-v3/v4/direct-joint、reports、runs | 大型模型/数据/运行记录来源已找到；没有另行训练、下载或续跑。 |
| 本机 `YOPO_继承网络研究` | 独立 git-dir `.research314/repository/.git`；HEAD `343990e55ee585a1f019c64608541c223e3475d6`，`research/yopo-3.1.5-joint-decision-refinement` | 有 3.1.5 报告、453 状态分析及原生控制参考。报告明确准入不通过、36 条新闭环未启动；不把离线存在率算作闭环成功。已有修改/删除未处理。 |
| 外盘同名目录 | outputs、runs、weights | 对应大型历史证据；原始目录保留。 |

旧三机台账记录了短距事件和引导探索的负结果；本轮只核验文件存在、版本、入口及指纹，
没有重跑这些对照，也没有声称复现其历史数值。它们可供 D1/D2 以后逐模块接回，需遵守
同一接口和故障测试。原项目 `env.sh` 指向的 Python/ROS/CUDA 环境已实际复用；D0 的 ROS
overlay 来自本次官方源码独立构建。

现有 `prepare_dual_simulator.py` 包含自动连接覆盖功能。D0 保持仿真资产字节一致，实际连接
由用户在原 UI 完成；自动连接工具只登记为以后运行层可复用的资产，没有借它混入多机场景。
