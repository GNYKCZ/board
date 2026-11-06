"""Analyze partial physical evidence without synthesizing a P2 capture."""
import argparse
import csv
import json
import shutil
from hashlib import sha256
from pathlib import Path
from statistics import mean, median
from archive_board_records import decode_dump, parse, select_kat
from archive_gateway_records import parse_packet

BOARD = Path(__file__).resolve().parents[1]

def main():
    ap = argparse.ArgumentParser(description=__doc__)
    for name in ('g', 'p1', 'out'):
        ap.add_argument('--'+name, type=Path, required=True)
    ap.add_argument('--session', type=Path, default=BOARD/'Gateway/TEST/three_session.json')
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    sources = {'g-original.packet': args.g, 'p1-original.packet': args.p1,
               'three_session.json': args.session,
               'cart_pole_25ms_kat.json': select_kat(args.p1.read_bytes())}
    for name, path in sources.items():
        shutil.copyfile(path, args.out/name)
    session = json.loads((args.out/'three_session.json').read_text())
    kat_raw = (args.out/'cart_pole_25ms_kat.json').read_bytes()
    kat = json.loads(kat_raw)
    _, rows, g = parse_packet((args.out/'g-original.packet').read_bytes(), session)
    p1 = parse(decode_dump((args.out/'p1-original.packet').read_bytes()), 1, kat, kat_raw)
    assert p1['run_id'] == session['manifest_sha256'][:32]
    assert len(rows) == p1['count'] == 24
    q = int(session['modulus'])
    inferred = []
    timeline = []
    delta = lambda a, b: (a-b) & 0xffffffff
    for i, (grow, prow) in enumerate(zip(rows, p1['rows'])):
        assert grow['step'] == prow['step']
        targets = kat['rounds'][i]['state_be_hex'] + [kat['rounds'][i]['output_be_hex']]
        for j, (own, target) in enumerate(zip(prow['values'], targets)):
            # State shares are conditional on the known-answer fixture; they
            # cannot independently validate that same fixture.
            reconstructed = grow['output_q32'] % q if j == 4 else int(target, 16)
            inferred.append(dict(round=i+1, step=prow['step'], field='output' if j==4 else f'state{j}',
                p1_share_hex=f'{own:032x}', inferred_p2_share_hex=f'{(reconstructed-own)%q:032x}',
                basis='G measured reconstructed output minus P1 share' if j==4 else 'KAT target minus P1 share; conditional',
                p1_onboard_flags=prow['flags'], independent_p2_capture=False))
        s, o, a, r = (grow[key] for key in ('sample_ms','output_ms','applied_ms','prepared_ms'))
        timeline.append(dict(round=i+1, step=grow['step'], sample_ms=s,
            sample_to_p1_ms=delta(grow['p1_ms'],s), sample_to_p2_ms=delta(grow['p2_ms'],s),
            output_latency_ms=delta(o,s), output_to_virtual_apply_ms=delta(a,o),
            maintenance_ms=delta(r,a) if grow['flags'] & 16 else None,
            ready_to_next_sample_ms=delta(rows[i+1]['sample_ms'],r) if i<23 and grow['flags']&16 else None,
            sample_interval_ms=delta(rows[i+1]['sample_ms'],s) if i<23 else None,
            output_interval_ms=delta(rows[i+1]['output_ms'],o) if i<23 else None,
            peer_arrival_difference_ms=abs(delta(grow['p1_ms'],s)-delta(grow['p2_ms'],s)),
            generated_at_ready=grow['generated'] if grow['flags']&16 else None,
            stock_at_ready=grow['stock'] if grow['flags']&16 else None))
    def stats(key):
        values=[row[key] for row in timeline if row[key] is not None]
        return dict(n=len(values),minimum=min(values),mean=mean(values),median=median(values),maximum=max(values),total=sum(values))
    metrics={key:stats(key) for key in ('output_latency_ms','output_to_virtual_apply_ms','maintenance_ms',
        'ready_to_next_sample_ms','sample_interval_ms','output_interval_ms','peer_arrival_difference_ms')}
    intervals=[r['sample_interval_ms'] for r in timeline if r['sample_interval_ms'] is not None]
    summary=dict(evidence='G + P1 physical captures; P2 missing', full_three_board_verified=False,
        same_physical_run_proven_by_packet=False,
        run_note='Fixed profile IDs repeat across runs; operator must confirm G/P1 came from the same run.',
        gateway=g,p1={k:v for k,v in p1.items() if k!='rows'},
        p1_all_rows_committed_and_onboard_kat_match=all(r['flags']==3 for r in p1['rows']),
        p1_onboard_checked_fields=sum(bool(r['flags']&2)*5 for r in p1['rows']),independent_host_two_share_checked_fields=0,
        inferred_output_shares=24,conditional_state_shares=96,
        metrics_ms=metrics,sample_intervals_over_25ms=sum(x>25 for x in intervals),
        sample_interval_peak_to_peak_ms=max(intervals)-min(intervals),
        sample_span_ms=delta(rows[-1]['sample_ms'],rows[0]['sample_ms']),
        first_sample_to_last_output_ms=delta(rows[-1]['output_ms'],rows[0]['sample_ms']),
        timing_note='Millisecond G software timestamps; shared snapshots within poll. Virtual samples/application; not sensor-to-PWM.')
    for name, data in [('timing.csv',timeline),('inferred-p2-shares.csv',inferred)]:
        with (args.out/name).open('w',newline='',encoding='utf-8-sig') as f:
            writer=csv.DictWriter(f,fieldnames=list(data[0]));writer.writeheader();writer.writerows(data)
    (args.out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n',encoding='utf-8')
    report = [
        '# G/P1 实物记录分析（P2 原包缺失）',
        '',
        '来源：随报告保存的G/P1原包。固定配置指纹本身不能证明同一物理轮次，需操作者确认。',
        '',
        'G 与 P1 包的 CRC、格式、配置检查通过。G 24 输出符合参考、无首错；P1完整本地记录的状态见summary.json。',
        f"P1板上核验字段数为{summary['p1_onboard_checked_fields']}；flags=3代表板上golden核验，flags=5仅表示已提交的本地份额。缺P2原包时不能完成主机双份额核验。",
        '',
        'P2 输出份额=(G 输出 mod q-P1 输出份额) mod q。四个状态份额只能用参考状态减 P1 份额条件推导；不得把这样构造的份额再与同一参考相加称为独立验证。详见 inferred-p2-shares.csv，未伪造 P2 包。',
        '',
        '所有时间来自 G 的毫秒软件快照。测量为公开数组提交、施加为虚拟确认，不是传感器到 PWM。',
        '',
        '| 指标(ms) | 数量 | 最小 | 平均 | 中位 | 最大 |',
        '|---|---:|---:|---:|---:|---:|']
    for key, stat in metrics.items():
        report.append(f"| {key} | {stat['n']} | {stat['minimum']} | {stat['mean']:.3f} | {stat['median']} | {stat['maximum']} |")
    report += ['', '| 步(从1编号) | 提交到输出ms | 输出到虚拟确认ms | 维护ms | 到下次提交间隔ms |',
               '|---:|---:|---:|---:|---:|']
    for row in timeline:
        vals=[row[k] for k in ('round','output_latency_ms','output_to_virtual_apply_ms','maintenance_ms','sample_interval_ms')]
        report.append('| '+' | '.join('—' if x is None else str(x) for x in vals)+' |')
    report += ['', f"首个提交到末个输出{summary['first_sample_to_last_output_ms']} ms；{len(intervals)}个采样间隔中{summary['sample_intervals_over_25ms']}个超过25 ms，间隔峰峰差{summary['sample_interval_peak_to_peak_ms']} ms。",
        '下步前缀准备和G维护可重叠，等待可能落在不同阶段。上述时间不能单独量化种子、域运算、通信和材料生成各自耗时。',
        'G接收两路结果的时间差不代表两板计算用时差。',
        '末步没有下一步维护；空值不按0参与统计。库存最终降到0不等于发生材料断供，末步之后本来无需材料。',
        '下一步增加微秒事件：各板种子/前缀完成、输入开始、SPI1各阶段、结果发布；G材料生成CPU占用及跨度、SPI2查询/四分片/信用确认、主循环最长执行段。跨板使用逻辑分析仪共同时间轴。']
    (args.out/'analysis.md').write_text('\n'.join(report)+'\n',encoding='utf-8')
    hashes={p.name:sha256(p.read_bytes()).hexdigest() for p in args.out.iterdir() if p.is_file()}
    (args.out/'manifest.json').write_text(json.dumps(hashes,indent=2)+'\n')
    print(json.dumps(summary,indent=2))

if __name__=='__main__':
    main()
