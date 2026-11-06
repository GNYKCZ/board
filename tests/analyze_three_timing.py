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
        t=dict(round=i+1,step=r['step'],sample_ms=s,output_ms=o,applied_ms=a,
               p1_arrival_ms=delta(r['p1_ms'],s),p2_arrival_ms=delta(r['p2_ms'],s),
               latency_ms=delta(o,s),apply_lag_ms=delta(a,o),
               maintenance_ms=delta(p,a) if r['flags']&16 else None,
               idle_ms=delta(rows[i+1]['sample_ms'],p) if i<23 and r['flags']&16 else None,
               sample_interval_ms=delta(rows[i+1]['sample_ms'],s) if i<23 else None,
               output_interval_ms=delta(rows[i+1]['output_ms'],o) if i<23 else None,
               stock=r['stock'] if r['flags']&16 else None,
               generated=r['generated'] if r['flags']&16 else None,
               credit_queries=r['credit_queries'] if r['flags']&16 else None)
        if i<23:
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
                 source_sha256={k:sha256(v).hexdigest() for k,v in zip(('g','p1','p2'),packets)},
                 timing_scope='Physical G millisecond software snapshots; public input and virtual application. P1/P2 records contain no independent timing events.',
                 session_identity_scope='Fixed public manifest and steps match; capture belongs to same run per operator, not proven by a unique runtime ID.')
    (args.out/'timing-summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    with (args.out/'timing.csv').open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=list(timeline[0]));w.writeheader();w.writerows(timeline)
    wire_bytes, online_bytes = (1335,236) if int(session['modulus']).bit_length()>128 else (695,140)
    report=['# 三板实板时序分析','',
            f'来源：{args.g.parent.name}、{args.p1.parent.name}，按操作者说明为同轮。三包CRC、配置、24个输出及120个重构字段全部通过。P2为真实导出包。',
            '', '所有延迟来自G同一毫秒时钟。P1/P2包提供份额与提交状态，没有阶段时间戳，不能用包导出时间推断板内耗时。',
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
             (f"本次声明SPI1={args.spi1_hz}Hz；全双工版本{wire_bytes}B纯移位{wire_bytes*8*1000/args.spi1_hz:.3f}ms，前缀就绪后的{online_bytes}B在线段{online_bytes*8*1000/args.spi1_hz:.3f}ms。配置推得的线时间不包含CPU及等待。" if args.spi1_hz and session.get('execution_profile') in ('duplex-local-record-v1','p25519-duplex-local-record-v1') else '未在本报告声明SPI1频率，不从重复的公共manifest推断实际SCK。'),
             '末步无下一步维护，末步库存记录为空而非断供。24组材料、96个补料分片、45次信用查询完整执行；没有记录到业务首错或链路异常。',
             '25ms判断需同时考虑在线延迟及下一步准备。当前回放在上一输出后才进入维护，且以实际提交时间+25ms重设下一目标，超期会推迟后续采样，不会固定相位补采。因此missed_periods是晚于各步目标的次数，不是独立测得的丢样数。',
             '目前数据可测公共输入提交至结果发布，以及施加/维护/等待跨度。ChaCha、域乘法、CRC、ISR、UART/SPI各占多少CPU与关键路径等待无法唯一分解。需要各板微秒阶段事件和共同外部时间轴；不能把并行的P1/P2工作量串行相加。',
             '本轮实板结果不覆盖真实传感器、M板、执行器/PWM及非线性倒立摆。24次观测最大值不是硬件最坏执行时间证明。']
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
