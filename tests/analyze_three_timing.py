"""Analyze a verified three-board physical capture using G's single clock."""
import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path
from statistics import mean, median
from archive_gateway_records import parse_packet
from archive_board_records import select_kat
from verify_three_gateway_records import verify_packets

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    for name in ('g','p1','p2','session','out'):
        ap.add_argument('--'+name,type=Path,required=True)
    ap.add_argument('--spi1-hz',type=int,help='Operator-confirmed SPI1 frequency for this capture')
    args=ap.parse_args(); args.out.mkdir(parents=True,exist_ok=True)
    packets=[getattr(args,k).read_bytes() for k in ('g','p1','p2')]
    session=json.loads(args.session.read_text())
    validation,_,_=verify_packets(*packets,session,select_kat(packets[1]).read_bytes())
    assert validation['passed'],validation
    _,rows,g=parse_packet(packets[0],session)
    delta=lambda a,b:(a-b)&0xffffffff
    timeline=[]
    for i,r in enumerate(rows):
        s,o,a,p=[r[k] for k in ('sample_ms','output_ms','applied_ms','prepared_ms')]
        t=dict(round=r['step']-session['first_step']+1,step=r['step'],sample_ms=s,output_ms=o,applied_ms=a,
               p1_arrival_ms=delta(r['p1_ms'],s),p2_arrival_ms=delta(r['p2_ms'],s),
               latency_ms=delta(o,s),apply_lag_ms=delta(a,o),
               maintenance_ms=delta(p,a) if r['flags']&16 else None,
               idle_ms=delta(rows[i+1]['sample_ms'],p) if i<len(rows)-1 and r['flags']&16 else None,
               sample_interval_ms=delta(rows[i+1]['sample_ms'],s) if i<len(rows)-1 else None,
               output_interval_ms=delta(rows[i+1]['output_ms'],o) if i<len(rows)-1 else None,
               stock=r['stock'] if r['flags']&16 else None,
               generated=r['generated'] if r['flags']&16 else None,
               credit_queries=r['credit_queries'] if r['flags']&16 else None)
        if i<len(rows)-1:
            assert t['sample_interval_ms']==sum(t[k] for k in ('latency_ms','apply_lag_ms','maintenance_ms','idle_ms'))
        timeline.append(t)
    metrics={}
    for k in ('p1_arrival_ms','p2_arrival_ms','latency_ms','apply_lag_ms','maintenance_ms','idle_ms','sample_interval_ms','output_interval_ms'):
        v=[r[k] for r in timeline if r[k] is not None]
        metrics[k]=dict(n=len(v),minimum=min(v),mean=mean(v),median=median(v),maximum=max(v),total=sum(v),peak_to_peak=max(v)-min(v))
    summary=dict(joint_verification=validation,metrics_ms=metrics,
                 first_sample_to_last_output_ms=delta(rows[-1]['output_ms'],rows[0]['sample_ms']),
                 intervals_over_25ms=sum(r['sample_interval_ms']>25 for r in timeline[:-1]),
                 intervals_equal_25ms=sum(r['sample_interval_ms']==25 for r in timeline[:-1]),
                 ready_by_25ms=sum(sum(r[k] for k in ('latency_ms','apply_lag_ms','maintenance_ms'))<=25 for r in timeline[:-1]),
                 configured_run_steps=session['steps'], retained_steps=len(rows),
                 full_run_missed_periods=g['missed_periods'],
                 all_run_max_sample_to_output_ms=g['all_run_max_sample_to_output_ms'],
                 all_run_max_sample_to_prepared_ms=g['all_run_max_sample_to_prepared_ms'],
                 all_run_max_latency_step=g['all_run_max_latency_step'],
                 source_sha256={k:sha256(v).hexdigest() for k,v in zip(('g','p1','p2'),packets)},
                 timing_scope='Physical G millisecond software snapshots; public input and virtual application. P1/P2 records contain no independent timing events.',
                 session_identity_scope='Fixed public manifest and steps match; capture belongs to same run per operator, not proven by a unique runtime ID.')
    diagnostics = [('G',g), *[(f'P{index}',board) for index,board in enumerate(validation['boards'],1)]]
    summary['preparation_diagnostics'] = {role:{key:board.get(key,{}) for key in
        ('preparation_metrics','preparation_metrics_us','preparation_peak_control_rounds')} for role,board in diagnostics}
    has_diagnostics = any(board.get('preparation_metrics') for _,board in diagnostics)
    summary['timing_scope'] = ('G millisecond milestones and board-local stage maxima; CPU slices use DWT, '
        'communication/preparation spans use sleep-inclusive TIM2; no cross-board clock subtraction.'
        if has_diagnostics else summary['timing_scope'])
    (args.out/'timing-summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    with (args.out/'timing.csv').open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=list(timeline[0]));w.writeheader();w.writerows(timeline)
    wire_bytes, online_bytes = (1335,236) if int(session['modulus']).bit_length()>128 else (695,140)
    report=['# 三板实板时序分析','',
            f'来源：{args.g.parent.name}、{args.p1.parent.name}，按操作者说明为同轮。配置运行 {session["steps"]} 拍，三包CRC、配置、保留的 {len(rows)} 个输出及 {validation["compared_fields"]} 个重构字段全部通过。',
            '', '逐拍端到端延迟来自G同一毫秒时钟。P板新增阶段峰值单独列出；导出时间不能用于推断板内耗时。' if has_diagnostics else '所有延迟来自G同一毫秒时钟。P1/P2包提供份额与提交状态，没有阶段时间戳，不能用包导出时间推断板内耗时。',
            '', '| 指标 | 最小ms | 平均ms | 中位ms | 最大ms | 峰峰差ms |','|---|---:|---:|---:|---:|---:|']
    for k,v in metrics.items():
        report.append(f"| {k} | {v['minimum']} | {v['mean']:.3f} | {v['median']} | {v['maximum']} | {v['peak_to_peak']} |")
    report+=['',f"首个提交至末个输出：{summary['first_sample_to_last_output_ms']} ms。23个提交间隔中{summary['intervals_over_25ms']}个超过25ms；恰好25ms的有{summary['intervals_equal_25ms']}个。固件missed_periods={g['missed_periods']}。",'',
             '逐步恒等式：提交间隔 = 提交到输出 + 输出到虚拟施加 + 维护 + READY后等待。本分析逐行校验此式。维护是施加后至下一次G READY的墙钟跨度，包含材料生成、分片/信用查询、等待与下步测量份额准备；不能当作纯CPU时间。',
             '', '| 步 | 提交→输出 | 输出→施加 | 维护 | 等待 | 下一提交间隔 | 输出间隔 | 库存 | 已生成 | 查询累计 |',
             '|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|']
    for r in timeline:
        report.append('| '+' | '.join('—' if r[k] is None else str(r[k]) for k in
                      ('round','latency_ms','apply_lag_ms','maintenance_ms','idle_ms','sample_interval_ms','output_interval_ms','stock','generated','credit_queries'))+' |')
    report+=['','P1/P2两路在G观察的到达时间已写入CSV；其差包含结果链路差异，不等于两板计算耗时差。',
             '两路结果到达与G发布的关系见CSV；这些毫秒快照不能单独证明两板CPU负载相同。',
             (f"本次声明SPI1={args.spi1_hz}Hz；全双工版本{wire_bytes}B纯移位{wire_bytes*8*1000/args.spi1_hz:.3f}ms，前缀就绪后的{online_bytes}B在线段{online_bytes*8*1000/args.spi1_hz:.3f}ms。配置推得的线时间不包含CPU及等待。" if args.spi1_hz and session.get('execution_profile') in ('duplex-local-record-v1','m127-long-ring-v1','p25519-duplex-local-record-v1','p25519-long-ring-v1') else '未在本报告声明SPI1频率，不从重复的公共manifest推断实际SCK。'),
             f"末步无下一步维护，末步库存记录为空。全程生成 {g['generated']} 组材料、发送 {g['fragments']} 个补料分片、查询信用 {g['credit_queries']} 次。",
             ('长跑采用首拍起点加整数倍25 ms的目标时基。记录只保留最后24拍，尾窗统计仅覆盖这段时间。全程固件统计另列在下文，missed_periods计数实际提交晚于计划时刻的次数。' if session['steps']>24 else '当前24拍回归以实际提交时间+25ms重设下一目标，超期会推迟后续采样。missed_periods计数晚于各步目标的次数。'),
             '目前数据可测公共输入提交至结果发布，以及施加/维护/等待跨度。ChaCha、域乘法、CRC、ISR、UART/SPI各占多少CPU与关键路径等待无法唯一分解。需要各板微秒阶段事件和共同外部时间轴；不能把并行的P1/P2工作量串行相加。',
             '本轮回放结果覆盖公共输入提交至G发布与虚拟施加。真实传感器、M板和PWM延迟须接入后测量。观测最大值还需结合故障边界与控制时延容限验收。']
    if session['steps']>24:
        report+=['','全程统计', '',
                 f"累计施加确认 {g['applied']} 拍，迟到计数 {g['missed_periods']}。",
                 f"全程提交到发布最大 {g['all_run_max_sample_to_output_ms']} ms，发生于绝对步 {g['all_run_max_latency_step']}。",
                 f"全程提交到G下拍准备最大 {g['all_run_max_sample_to_prepared_ms']} ms。该值仍须补充P板前缀与M执行时序测量。",
                 '固件在每拍用明文递推核对输出，归档的完整状态份额联合核验覆盖末尾24拍。']
    if has_diagnostics:
        wall = {'refill_start_max_cycles','spi2_transaction_max_cycles','p1_to_publish_max_cycles',
                'credit_round_trip_max_cycles','prefix_preparation_max_cycles','prefix_transfer_max_cycles'}
        report += ['', '板内阶段峰值', '',
            'DWT用于短计算段，包含被中断占用的周期；TIM2墙钟包含休眠和等待。为统一编码，TIM2微秒差乘72存储，解析时除72。各峰值可能发生于不同拍，且阶段可能重叠，不能相加。控制拍号为统计更新时的业务上下文，0表示启动；预生成材料可能属于未来拍。', '',
            '| 板 | 指标 | 类型 | 最大µs / 次数 | 峰值控制拍号 |', '|---|---|---|---:|---:|']
        for role,board in diagnostics:
            for name,value in board.get('preparation_metrics',{}).items():
                count = name.endswith('_count')
                kind = '次数' if count else '墙钟' if name in wall else 'DWT周期折算'
                peak = board.get('preparation_peak_control_rounds',{}).get(name,'—')
                report.append(f'| {role} | {name} | {kind} | {value if count else f"{value/72:.3f}"} | {peak} |')
        report += ['', 'G材料组CPU为一组内dealer轮询切片周期之和的全程最大值；单切片峰值另列。P前缀准备从start_seed到前缀打开完成，包含种子准备、前缀交换与打开，尚未包含start_seed之前的记录和测量份额准备。IRQ指标从首次未消费外设IRQ入口到主循环取统计点，不等于硬件请求到特定回调的完整服务延迟。']
    old=Path(__file__).resolve().parents[1]/'results/g-p1-20261105-2029-report/summary.json'
    if old.exists():
        before=json.loads(old.read_text())['metrics_ms']
        report+=['','## 与旧版本单次实测比较','', '| 指标 | 旧平均/最大ms | 新平均/最大ms |','|---|---:|---:|']
        for oldkey,newkey in [('output_latency_ms','latency_ms'),('maintenance_ms','maintenance_ms'),('sample_interval_ms','sample_interval_ms')]:
            a,b=before[oldkey],metrics[newkey]
            report.append(f"| {newkey} | {a['mean']:.3f} / {a['maximum']} | {b['mean']:.3f} / {b['maximum']} |")
        report+=['','旧实验缺P2包，且仅各一次实测；此表反映端到端运行改善，不能用来声称某个算术内核的加速倍数。']
    (args.out/'timing-analysis.md').write_text('\n'.join(report)+'\n',encoding='utf-8')
    print(json.dumps({k:v for k,v in summary.items() if k!='joint_verification'},indent=2))
    print(json.dumps(timeline,indent=2))

if __name__=='__main__':main()
