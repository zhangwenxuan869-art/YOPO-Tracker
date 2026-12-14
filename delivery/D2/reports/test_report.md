# D2 测试记录与未通过项

正确性审计见 [evidence_audit.json](../metrics/evidence_audit.json)，不把方法资格或性能失败改成通过。

| 检查 | 实际结果 |
|---|---|
| pytest完整入口 | 77通过、0失败、0跳过；含原回归、来源/复位/时间/记录边界 |
| 原版全格M08 | 3299帧、49485格，终态/目标/时长最大差0；P95约0.301ms |
| D1完整索引 | 530有效配对、实际守恒与拒绝；共同真值298/300 |
| 世界/ROS隔离 | 21运行单Unity连接、3私有无真值订阅、输入来源/指纹/位姿/截止期均逐条审计 |
| 实际原生接收 | 各源PVA回显数值无不一致；不替代执行误差或安全验证 |
| 固定同输入 | 各5次200预热+2000稳定；S1/S3/P3原容差通过；B3各3/6600失败 |
| B3下游准入 | 未通过。1/2/3批次换序验收及3机连续批量命令等价依赖延期，未假报GPU跳过或通过 |
| 连续回放 | 故障段3源+当前3源记录输出逐字节命令一致；实际GPU单样本3源共213前向、2874命令数值一致 |
| 严格实时预算 | 未通过：详见全部21运行摘要/分项CSV，缺计划保留分母 |
| 长段跟踪 | 未通过：1800秒进程记录完整，有触地失败，未称稳定成功 |

所有实际执行命令与退出码在 [offline_protocol.json](../metrics/offline_protocol.json)；其B3 failed_mode_qualifications 为失败结论，子进程exit0仅表示测量正常结束。中断的offline01及失败启动、严格停止的offline02原记录保留外盘；正式汇总复用了已完成的准备/首轮结果，并明确记录reused_from。只读恢复原环境，没有升级Torch或改权重。

FP32原始容差未改变。B3的15次失败出现属于3个真实样本在5轮重复，不是15个独立样本；[具体格点与FP64诊断](../metrics/B3_numeric_diagnostic.json)。旧 all_grid_max_abs 是混合P/V/A分量数值最大值，不能直接当米制误差。

复现：`python -m pytest -q`、`python -m experiments.d2.offline_protocol ...`、`python -m experiments.d2.audit ...`、`python -m experiments.artifacts verify --stage-dir delivery/D2`，准确参数见复现文档。D0/D1材料摘要仍保持原值；本次只补充修正说明，不覆盖历史。
