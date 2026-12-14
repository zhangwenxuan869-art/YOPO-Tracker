"""Build stage-D2 review materials from completed checks; negative gates stay negative."""
import argparse,csv,json,shutil
from pathlib import Path
import numpy as np
from experiments.d2.package import archive
from experiments.baseline_probe import sha256

PARENT='d3769b6442339d77e355c9946ad0f359a2545d70'
BASE='d313f8610195dc986caceff7a3616f63d7e6f31f'

def read(p):return json.loads(Path(p).read_text())
def write(p,x):p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(x,ensure_ascii=False,indent=2)+'\n')

def main():
    p=argparse.ArgumentParser()
    for k in ['runtime','offline','protocol','packages','audit','out']:p.add_argument('--'+k,required=True)
    a=p.parse_args();runtime=Path(a.runtime);offline=Path(a.offline);protocol=Path(a.protocol);packages=Path(a.packages);out=Path(a.out);out.mkdir(parents=True,exist_ok=False)
    repo=Path(__file__).resolve().parents[2]
    def cp(src,dst):
        target=out/dst;target.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(src,target)
    audit=read(Path(a.audit)/'audit.json');assert audit['baseline_interface_checks_pass']
    manifest=read(offline/'offline.json');assert manifest['status']=='CHECKS_FINISHED_REQUIRES_REVIEW_AND_PACKAGING'
    package_index=read(packages/'packages.json');fixed=[];live=[];frame_files=[]
    for path in sorted((offline/'analyses').glob('*/summary.json')):
        d=read(path);live.append(d);cp(path,'metrics/live/'+path.parent.name+'.json')
        for file in path.parent.glob('*.csv'):frame_files.append(('live/'+path.parent.name+'/'+file.name,file))
    for path in sorted(offline.glob('fixed_*/summary.json')):
        d=read(path)
        with (path.parent/'cycles.csv').open()as f:cycles=list(csv.DictReader(f))
        d['network_and_transport_ms']={key:float(value)for key,value in zip(['p50','p95','p99','max'],np.percentile([float(r['network_and_transport_ms'])for r in cycles],[50,95,99,100]))}
        d['run']=path.parent.name;fixed.append(d);write(out/'metrics/fixed'/(path.parent.name+'.json'),d)
        for file in path.parent.glob('*.csv'):frame_files.append(('fixed/'+path.parent.name+'/'+file.name,file))
        cp(path.parent/'resources.json','metrics/fixed_resources/'+path.parent.name+'.json')
        for file in path.parent.glob('*peak.json'):cp(file,'metrics/fixed_resources/'+path.parent.name+'_'+file.name)
    archive(out/'metrics/detailed_metrics.tar.xz',frame_files,{'scope':'all per-frame live error/timing/team diagnostics plus all2000 stable-cycle CSVs per fixed-input repeat; failed modes and episodes retained'})
    for file in packages.iterdir():
        if file.is_file():cp(file,'samples/'+file.name)
    for file in (offline/'visuals').iterdir():
        if file.suffix=='.mp4':cp(file,'videos/'+file.name)
        elif file.suffix=='.png':cp(file,'figures/'+file.name)
        elif file.name=='video_index.json':cp(file,'videos/'+file.name)
        elif file.suffix=='.csv':cp(file,'metrics/'+file.name)
    for file in (offline/'geometry_figures').glob('*'):cp(file,'figures/'+file.name)
    for src,dst in [
        (runtime/'independent_d1_motion/summary.json','metrics/d1_motion.json'),(runtime/'independent_d1_motion/frames.csv','metrics/d1_motion_frames.csv'),
        (runtime/'d1_epoch_reaudit/analysis.json','metrics/d1_epoch_reaudit.json'),(runtime/'d1_epoch_reaudit/strict_frames.csv','metrics/d1_strict_frames.csv'),
        (runtime/'native_geometry_audit_01/geometry.json','metrics/native_geometry.json'),
        (offline/'render_attitude_audit/summary.json','metrics/render_attitude.json'),(offline/'render_only/summary.json','metrics/render_only.json'),
        (offline/'native_audit/summary.json','configs/native_source_audit.json'),(offline/'native_audit/instrumentation.patch','configs/native_instrumentation.patch'),
        (offline/'native_audit/source_files.json','configs/native_source_files.json'),(runtime/'world_variant.json','configs/unity_variant.json'),
        (runtime/'simulation_isolation.json','configs/simulation_isolation.json'),(runtime/'unity_tcp_isolation_observation_01.json','configs/unity_tcp_isolation.json'),
        (runtime/'gpu_clock_observation_01.json','configs/gpu_clock_observation.json'),(offline/'input_cache.json','configs/volatile_input_cache.json'),
        (protocol/'protocol.json','metrics/protocol.json'),(offline/'offline.json','metrics/offline_protocol.json'),
        (Path(a.audit)/'audit.json','metrics/evidence_audit.json'),(runtime/'batch_numeric_diagnostic_01/diagnostic.json','metrics/B3_numeric_diagnostic.json'),
        (offline/'legacy_regression/legacy_all_grid.json','metrics/legacy_all_grid.json'),
        (offline/'pytest.xml','logs/pytest.xml'),(offline/'pytest.log','logs/pytest.log'),
        (runtime/'logs/formal_protocol_02.log','logs/formal_protocol.log'),(runtime/'logs/offline_protocol_03.log','logs/offline_protocol.log'),
        (runtime/'logs/review_old_probes_v2.log','logs/frozen_D1_counterexamples.log'),
        (runtime/'logs/record_boundary_v2.log','logs/record_boundary.log'),(runtime/'logs/comparison_parity.log','logs/comparison_parity.log')]:cp(src,dst)
    dataset=Path(manifest['dataset_root'])
    for name in ['manifest.json','groups.json','states.json']:cp(dataset/name,'configs/fixed_dataset_'+name)
    for file in (offline/'fixed_S1_01/reference').glob('*.npy'):cp(file,'metrics/fixed_reference/'+file.name)
    for file in (repo/'configs/coop/d2').iterdir():cp(file,'configs/'+file.name)
    for file in offline.glob('*replay*.json'):cp(file,'metrics/replays/'+file.name)
    for name in ['artifacts_D0.log','artifacts_D1.log','native_audit.log','d1_input_index.log','render_attitude_audit.log']:
        src=offline/name
        if src.exists():cp(src,'logs/'+name)
    # Reused preparation logs remain in the original immutable attempt.
    prior=runtime/'offline_protocol_01'
    for name in ['native_audit','d1_input_index','render_attitude_audit']:
        if not(out/'logs'/f'{name}.log').exists():cp(prior/(name+'.log'),'logs/'+name+'.log')
    summary={'review_date':'2026-12-15 Asia/Shanghai','parent_sha':PARENT,'base_sha':BASE,'pytest':audit['tests'],'fixed_input_repeats':fixed,'live_episode_count':len(live),'mode_numeric_qualification':audit['mode_numeric_qualification'],'B3_admission_allowed':False,'strict_realtime_pass_all_runs':False,'tracking_stability_pass_all_runs':False,'at_least_one_true_three_source_loop':audit['at_least_one_true_three_source_loop'],'D3_started':False,'scope':'D2 implementation and credible positive/negative experimental evidence; not all acceptance gates passed'}
    write(out/'metrics/summary.json',summary)
    config={'planning_hz':10,'control_hz':50,'effective_lead_ms':100,'internal_deadline_ms':90,'fresh_input_ms':75,'derived_result_entry_ms':100,'pose_bracket_ms':40,'body_prediction_horizon_max_ms':150,'legacy_EKF_dt_s':1/30,'legacy_EKF_time_is_not_wall_time':True,'network_weights_changed':False,'raw_camera':[480,270],'network_input':[320,192],'precision':'CUDA float32','TF32':False,'B3_tolerance':{'atol':1e-5,'rtol':1e-4,'passed':False},'target_supervision_height_m':1.2000000476837158,'pixel_identity_labelled':False,'no_fusion_no_peer_guidance_no_joint_planning_no_training':True}
    write(out/'configs/algorithm.json',config)
    table=[]
    for mode in ['S1','S3','B3','P3']:
        runs=[d for d in live if d['mode']==mode and not d['run'].endswith('S3_stability_30min')]
        values=[s['end_to_end_ms']['p95']for d in runs for s in d['sources']if s['end_to_end_ms'].get('n')]
        rates=[s['valid_new_plan_hz']for d in runs for s in d['sources']];rtf=[v for d in runs for v in d['native_step_RTF'].values()]
        fixed_mode=[d for d in fixed if d['mode']==mode]
        table.append(f"| {mode} | {len(runs)} | {min(values):.2f}–{max(values):.2f} | {min(rates):.3f}–{max(rates):.3f} | {min(rtf):.6f}–{max(rtf):.6f} | {'未通过：每轮3/6600' if mode=='B3' else '通过'} |")
    table='\n'.join(table)
    stage=f'''# D1 修复与 D2 三机基准：待用户审查

本次交付的是实现及完整正负结果，**不表示全部验收门槛通过**。D1 工程遗留问题已修复并回归；D2 已建立同世界原生三机、真实不同视角、独立状态与四种 GPU 组织。B3 未通过原 FP32 数值容差；所有组的严格实时性及稳定跟踪未获通过。B3 不准入后续等价通路，D3 未开始、未授权自动继续。

父提交 `{PARENT}`，原版基线 `{BASE}`。原 YOPO、权重、Controller、UnityConnector 和 delivery/D0、D1 保留原字节；新原生控制器副本仅增加 TF 唯一命名、成功积分步数和原守卫后的命令回显。397 个原生源码文件逐项核验。权重 SHA-256 为 `a625490468cb8734867e51d2af2be68a8182bcbbbb1e0401b1d2a32e6ccd5f7f`。

## 复核与实现

详见 [D1 审查回应](d1_review_response.md)。独立重读完整 CDR 后，原主段目标真值覆盖为298/300、机体299/300、共同298/300；严格有效配对530，旧531含389ms超龄开局。完整轻量到达/内容摘要/位姿/轮次/拒绝索引及争议原帧随包提供。新同步器有5ms重排等待、独立75ms新鲜窗、100ms清理窗、有界元数据和完整守恒；输入与捕获位姿、五输出、在途槽和实际命令按世界实例/公共轮次/局部代次/来源/序号绑定。真实执行100次复位测试；旧结果、错机/错世界/错位姿、错误槽与摘要均有反例。

原场景的三架飞机、六个 RGB-D 相机和同一个人物在共同世界中运行。逐机扰动只改变自身视角，队友可进入另机视线；深度ROI中位数约4.75→2.32→4.74m。实测相机沿机体前向0.16m，不能沿用几何夹具的z=0.1m声明。原网络监督为机体系等效目标点，冻结K=160/零平移语义保留；未把回归u/v直接当物理光学像素取局部深度。

独立公式与Unity投影API差约0.000168px，这是几何自洽检验，**不是人物像素标注误差**。非零姿态纯渲染fixture的3456样本最大姿态差0.1014°、安装位置残差8.80mm，包含发布/应用延迟；不认证精确硬件曝光。原生动力学为各机独立积分，机间最近距离为几何诊断，不能声称完成刚体接触验证。

## 实验与未通过结果

每模式5次220s：200个预热名义周期之后固定统计2000周期，缺输入/缺计划/拒绝均保留分母；另有真实1800s连续运行。所有运行从已核验初态启动。配置100ms公共未来生效、90ms截止；旧参考执行至生效时刻，候选拒绝回滚完整多项式/滤波状态。自身最新里程计常速度外推仅用于未来起点，目标解码沿用捕获位姿；这属于显式时序适配，不应将失败唯一归因于原网络。

| 模式 | 短重复 | 实际原生PVA接收P95范围(ms) | 完整新轨迹接收Hz范围 | RTF范围 | 同输入原始输出容差 |
|---|---:|---:|---:|---:|---|
{table}

要求为P95≤100ms、超100ms≤1%、新计划≥9.9Hz、RTF≥1；**未达标**。采用新观测而沿用旧轨迹单列为adoption上界，不冒充新计划。新轨迹计数保守地要求多项式数值变化；相同系数重算无法从旧日志区分，采用上界也另报。实际原生PVA回显发生在未来生效后，包含调度等待；另列计算就绪、采用、首次接收，不能把本地就绪冒充独立控制器接收。未实现原生带未来时刻的整条计划接收接口，不能宣称该段预算合格。

30分钟程序持续运行但三机触地，RTF约0.9976–0.9977；这不是30分钟稳定跟踪通过。正常初态之后失败，不能重新归入异常开局。所有失败后阶段保留，健康前缀仅作另列定位诊断；跟踪/安全总结果不裁掉失败。原EKF仍以1/30回调步长计时，名义10Hz及实际丢帧下不等于真实盲时；未冒充D3时间对齐滤波器。

纯渲染独立条件仅收到约4.8Hz/路，源戳至DDS发布中位数约62/123/184ms，说明该条件的采集链路已经慢；场景姿态、渲染与硬件时钟状态和闭环条件不同，不能把差值全解释为网络加速。帧率、计算、排队、未来等待和实际原生接收分别记录；源端发射总数/链路丢包率、单独D2H等不可观测分项不填假零。

四模式固定同输入5×(200+2000)另测：2200组三源、6600个真实单机输入，均CUDA FP32且TF32关闭。完整数据从外盘预载入6.49GB可释放共享内存并校验源摘要，磁盘读取移出推理计时，RAM缓存属共同准备开销。S1/S3/P3所有五输出、掩码、固定历史NMS选择通过原容差；B3每次相同3个样本越界，最大endstate原始差2.2576e-5。没有掩码/选择翻转，不等于原始输出准入通过。FP64交叉计算支持累积舍入解释，强制确定性cuDNN仍不能消除；**未放宽atol=1e-5、rtol=1e-4**。B3批次换序准入与连续批量命令等价依赖延期，未报告成通过。原方案D2允许各模式失败如实记录、至少一条真实通路闭环；本交付依此提交可信负结果，不把失败模式或工程预算判作节点成功。

## 定位研究证据与边界

D1运动组74次接受中仅54次误差≤0.5m；232–246帧15次高分接受均超限，误差中位数1.108m，离线替换距离分量后15/15达标、仅替换方向1/15。此为误差分量诊断，不是已证实的唯一根因，更未把真值用于在线。D2逐距离分箱、健康前缀与全段误差、未融合本地点共同时轴诊断均随CSV保留。该时轴回看后来采用的候选在本地何时计算就绪，未模拟实际跨机共享接收，不能当作当前团队可用信息或增益。多机提供独立视角并不证明误差独立或融合增益；无人物像素身份标注，不能当论文覆盖率。

完整回放不加载录制逐帧状态：原回调、原时钟调用与显式适配器输入顺序重算；active/pending及拒绝回滚仅用本地已计算快照。前缀等到候选采用/取消后关闭，中断不能写成clean。真实GPU重放3机213次前向、2874条实际命令均满足数值容差，最大命令差约6.02e-6；离散状态/NMS选择一致。记录输出回放另要求命令逐字节一致，二者分开。

原网络/权重保持，未融合、未共享目标引导、未联合选轨、未训练。未完成的实时性、稳定跟踪和B3资格需用户审查决定补验方向，**不自动进入D3**。

[测试与命令](test_report.md) · [复现和公开数据边界](../reproducibility/run_instructions.md) · [审查分包](../samples/README.md) · [资源图](../figures/resources_and_latency.png) · [首次触地片段](../videos/first_ground_failure.mp4)
'''
    (out/'reports').mkdir(exist_ok=True);(out/'reports/stage_report.md').write_text(stage)
    cp(repo/'delivery/D2/reports/d1_review_response.md','reports/d1_review_response.md')
    response=(out/'reports/d1_review_response.md').read_text().replace('执行结果待最终测试表填写','S1/S3/P3通过；B3每轮3/6600原始终态分量越界且未准入，未出现掩码/NMS翻转。完整回归77项通过')
    (out/'reports/d1_review_response.md').write_text(response)
    cp(repo/'delivery/D2/reproducibility/run_instructions.md','reproducibility/run_instructions.md')
    test=f'''# D2 测试记录与未通过项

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
'''
    (out/'reports/test_report.md').write_text(test)
    entries=[]
    for item in package_index['packages']:
        name=item['archive'];entries.append(f"| [{name}]({name}) | {item['members']} | {item['bytes'] if 'bytes'in item else (packages/name).stat().st_size} | `{item['sha256']}` |")
    (out/'samples/README.md').write_text('# D2 可下载审查分包\n\n先核验整包SHA256，再在新目录逐成员校验。元数据含所有重复和失败，原始子集有固定选择规则；完整长段像素仍在本机外盘。批量失败原帧全部纳入，不用子集估计总体准确率。\n\n| 分包 | 成员 | 字节 | SHA256 |\n|---|---:|---:|---|\n'+'\n'.join(entries)+'\n\n连续前缀为真实原回调、原始CDR、时钟和五输出；复位故障包注明早期集成时序，不能替代正式100ms性能结果。raw_review_groups.json为精确来源/轮次/捕获戳/原始文件映射。完整数值与性能分项CSV另在metrics/detailed_metrics.tar.xz。\n')
    write(out/'configs/stage_basis.json',{'stage':'D2','parent_sha':PARENT,'baseline_sha':BASE,'review_date':'2026-12-15','acceptance':'positive and negative evidence for review; B3, realtime and stable tracking not passed','D3_authorized':False})
    print('BUILT',out,'files',sum(p.is_file()for p in out.rglob('*')))

if __name__=='__main__':main()
