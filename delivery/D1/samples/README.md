# 样本与连续回放

旧 `delivery/D0/samples/d0_review_100.tar.xz` 保持不变。本目录提供新的34/33/33分层100帧：6帧异常开局只供负例审查；其余覆盖正常时段、复位、确认/拒绝、目标运动、遮挡及完整尾段。清单 `review_indices.json` 标明每帧来源/hash/phase/真值可用性；不得用该审查子集估计全量性能。

| 包 | 内容 |
|---|---|
| official_take01_review_continuous.tar.xz |34帧原NPZ及reset440–505、straight511–576、turn649–714连续窗口|
| official_respawn_review_continuous.tar.xz |33帧原NPZ及reset789–854|
| official_sweep_review_continuous.tar.xz |33帧原NPZ及reset121–186、occlusion194–259、skew410–475|
| complete_callback_replay.tar.xz |完整新主段300策略/1436回调原字节与完整评价/控制派生视图，可核549条现场命令|
| distance_02_05.tar.xz |2/5m各45帧原策略流及全部GT/odom/时钟|
| distance_10_15.tar.xz |10/15m同上|
| distance_20_25_clock.tar.xz |20/25m及5m时钟校准对照同上|

原抽样在`exact_samples/`保持完整NPZ字节；额外连续帧在`continuous/`仅删除可由原RGB-D精确重建的`input_rgbd`，用`input_rgbd_sha256_utf8`记录张量hash，其余原数组全保留。没有策略前向的回调本就没有该张量。所有成员都有SHA；原NPZ的来源hash与派生文件hash分别列出，不能混淆。

完整回调包中policy两文件原字节保留，evaluation移除重复RGB/depth后重写blob offset和seq，保留original_seq；不是原evaluation文件字节副本。距离包保留全部评价事件及图像时钟元数据，只省略评价图像载荷；对应45帧策略入口原始色深仍在policy中。旧窗口不能重建缺失的旧yaw/回调时序，不能被称作旧全命令回放。真值只在evaluation；policy raw没有添加GT。

GitHub页面可看报告、CSV与图；tar.xz请下载后按复现说明校验/解压。每个文件均低于GitHub100MiB限制，完整回调包约95.3MiB。完整本机原始数据和失败试验仍保留外盘，不以样本包覆盖它们。
