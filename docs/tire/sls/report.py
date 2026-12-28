#!/usr/bin/env python3
"""python3 docs/tire/sls/report.py [target/tire-sls/m7] > summary.md"""

import csv
from collections import defaultdict
from pathlib import Path
import sys

TIRE = Path(__file__).resolve().parents[1]
OUT = Path(sys.argv[1]) if len(sys.argv) > 1 else TIRE.parents[1] / 'target/tire-sls/m7'


# SLS-C-v1 protocol. Reject truncated captures, including two files truncated
# on the same window boundary (which zip(strict=True) alone cannot detect).
EXPECTED = dict(metrics=9, convergence=749, energy=749, phase=288, periodic=96,
                cycles=48, cases=720, sweep=72, matrix=72, locked_stop=24,
                curves=513, traction=63)


def read(name, folder=OUT):
    path = folder / (name + '.csv')
    with path.open(encoding='utf-8', newline='') as f:
        rows = list(csv.DictReader(f))
    if folder == OUT and len(rows) != EXPECTED[name]:
        raise ValueError(f'{path}: expected {EXPECTED[name]} rows, got {len(rows)}')
    if any(v is None or v.lower() in ('nan', 'inf', '-inf') for r in rows for v in r.values()):
        raise ValueError(f'{path}: incomplete or nonfinite data')
    return rows


def table(*headers):
    print('\n|', ' | '.join(headers), '|')
    print('|' + '---|' * len(headers))


def row(*cells):
    print('|', ' | '.join(map(str, cells)), '|')


def nominal(folder):
    return {(r['class'], r['axis']): r for r in read('metrics', folder)
            if r['fz_N'] == '3500' and (folder != TIRE / 'm0' or r['model'] == 'Mixed')}


print('## M10 数值门槛（单轮台架）\n')
print('### 名义迁移（3500 N，定温）\n')
print('legacy = M0 Mixed（暂用目标），A = M5 瞬时弱化，B = M6 线弹性恒 μ，C = SLS 恒 μ。'
      '各列为斜率 / 扫描峰值（N），峰值只在滑移 0–0.20 内搜索。')
legacy, a, b, c = map(nominal, [TIRE / 'm0', TIRE / 'm5', TIRE / 'm6/B', OUT])
table('胎 / 方向', 'legacy', 'A', 'B', 'C', 'C 对 legacy 差 (%)', 'C 峰位 / 0.5 力 (N) / t63 (ms)')
failed = []
for key, current in c.items():
    fields = ('slope_N', 'peak_N')
    pairs = [' / '.join(f'{float(m[key][k]):.0f}' for k in fields) for m in (legacy, a, b, c)]
    delta = [100 * (float(current[k]) / float(legacy[key][k]) - 1) for k in fields]
    if any(abs(d) > 5 for d in delta):
        failed.append(' '.join(key))
    row(' '.join(key), *pairs, ' / '.join(f'{d:+.2f}' for d in delta),
        f"{current['peak_slip']} / {float(current['post_N']):.0f} / {current['t63_ms'] or '缺'}")
print(f"\n斜率或峰值超 5%：{len(failed)}/{len(c)}。" + '、'.join(failed))

for name in ('sweep', 'matrix', 'curves', 'traction'):
    read(name)
stops = read('locked_stop')
print('\n### 100 km/h 抱死停车代理（3500 N）\n')
print('单轮，固定载荷；不含整车载荷转移和制动器响应。')
table('轮胎', '热反馈', '停车距离 (m)', 'Df (J)', 'Dv (J)', '末温 (°C)')
for r in stops:
    if r['fz_N'] == '3500':
        row(r['class'], r['feedback'], *(f'{float(r[k]):.3f}' for k in
            ('locked_stop_m', 'df_J', 'dv_J', 'end_C')))

conv, energy = read('convergence'), read('energy')
keys = 'case start_ms end_ms sectors hz axis ref_sectors ref_hz'.split()
for r, e in zip(conv, energy, strict=True):
    if any(r[k] != e[k] for k in keys):
        raise ValueError('convergence.csv 与 energy.csv 窗口不匹配')
    r.update(e)


def standard(r):
    return r['sectors'] == '96' and r['hz'] == '1000'


def reversal(rows):
    r = next(r for r in rows if standard(r) and r['axis'] == 'time'
             and r['case'] == 'reversal' and r['start_ms'] == '20' and r['end_ms'] == '25')
    return ' / '.join(f'{float(r[k]):.3f}%' for k in ('force_err_pct_nom', 'heat_err_pct_ref'))


phase, periodic = read('phase'), read('periodic')


def ripple(rows):
    return ' / '.join(f"{float(r['pooled_fx_pp_pct_nom']):.3f}%" for r in rows
                      if r['case'] == 'combined' and r['fz_N'] == '3500'
                      and r['sectors'] in ('96', '192') and r['phase_pitch'] == '0')


print('\n### Street 3500 N 两例复测\n')
print(f"- 联合滑移，短预热 Fx 峰峰值（96 / 192 点）：A {ripple(read('phase', TIRE / 'm5'))}，C {ripple(phase)}。")
print(f"- 反向 20–25 ms，96 点 1 kHz 对 8 kHz（合力 / 热量差）：A {reversal(read('convergence', TIRE / 'm5'))}，C {reversal(conv)}。A 热量仅滑动，C 含内耗。")

print('\n### 时间与空间加密\n')
print('时间固定点数对 8 kHz；空间固定频率对 1024 点（8 kHz 对 2048 点）。'
      '合力 / Mz 按名义尺度，限 2% / 5%；Df、Dv、总热各限 max(参考值的 3%, 1e−6 J)。'
      '按比较窗计，标准行是子集；不计参考自比。')
table('比较', '窗数', '最大合力 / Mz 差 (%)', '力 / 矩超限数', 'Df / Dv / 热超限数', '超限工况')


gate_failures = list(failed)


def compare(label, rows):
    errors = [[float(r[k]) for k in ('force_err_pct_nom', 'mz_err_pct_nom')] for r in rows]
    flags = [[f > 2, m > 5] + [r[k + '_ok'] != 'true' for k in ('df', 'dv', 'heat')]
             for r, (f, m) in zip(rows, errors)]
    counts = [str(sum(col)) for col in zip(*flags)]
    bad = sorted({r['case'] for r, flag in zip(rows, flags) if any(flag)})
    if bad:
        gate_failures.append(label)
    row(label, len(rows), ' / '.join(f'{max(col):.3f}' for col in zip(*errors)),
        ' / '.join(counts[:2]), ' / '.join(counts[2:]), '、'.join(bad) or '无')


for axis, field, label, unit in [('time', 'hz', '时间', 'Hz'), ('space', 'sectors', '空间', '点')]:
    subset = [r for r in conv if r['axis'] == axis]
    for value in sorted({r[field] for r in subset}, key=int):
        compare(f'{label} {value} {unit}', [r for r in subset if r[field] == value])
    compare(label + ' 96 点 1 kHz', [r for r in subset if standard(r)])

print('\n全部比较窗最大绝对差（按实际生效的容差分组）：')
for field, name in [('df', 'Df'), ('dv', 'Dv'), ('heat', '总热')]:
    relative, absolute = [], []
    for r in energy:
        if r['axis'] == 'reference':
            continue
        ref = abs(float(r[f'ref_{field}_J']))
        diff = abs(float(r[field + '_J']) - ref)
        if 0.03 * ref >= 1e-6:
            relative.append(100 * diff / ref)
        else:
            absolute.append(diff)
    print(f'- {name}：相对差 {max(relative):.3f}%；近零绝对差 {max(absolute):.3g} J。')

print('\n### 相位与周期\n')
print('按工况、载荷、点数组合统计，合并 8 相位的完整 1 ms 步，Fx 或 Fy 峰峰值超名义力 1% 计超限。'
      '短预热仅作对照；末圈须全部相位连续两圈满足台架周期判据。')
table('采样', '点数', '有效 / 总组', '最大 Fx / Fy (%)', '超限组')
for name, data in [('短预热', phase), ('末圈', periodic)]:
    groups = defaultdict(list)
    for r in data:
        groups[int(r['sectors']), r['case'], r['fz_N']].append(r)
    for n in sorted({k[0] for k in groups}):
        subset = [g for k, g in groups.items() if k[0] == n]
        valid = [g[0] for g in subset if len({r['phase_pitch'] for r in g}) >= 8
                 and all(r.get('periodic', 'true') == 'true' for r in g)]
        pp = [[float(r[f'pooled_f{i}_pp_pct_nom']) for i in 'xy'] for r in valid]
        if name == '末圈' and (len(valid) != len(subset) or any(max(p) > 1 for p in pp)):
            gate_failures.append(f'{name} {n}')
        row(name, n, f'{len(valid)}/{len(subset)}',
            ' / '.join(f'{max(col):.3f}' for col in zip(*pp)) or '—',
            sum(max(p) > 1 for p in pp) if pp else '—')
print(f"\n未达周期：{sum(r['periodic'] != 'true' for r in periodic)}/{len(periodic)} 相位记录。")

cycles, cases = read('cycles'), read('cases')
# Time and space comparisons can share the same physical window.
windows = list({tuple(r[k] for k in keys[:5]): r for r in energy}.values())
print('\n### 能量（J）与约束\n')
print('闭合循环取预热后 20 ms；另列反向单窗。绝对残差限 Σabs(Win) 的 1%，卸载/重入窗另加初始库存作分母，全零限 1e−6 J。')
table('96 点', 'Hz', 'Df', 'Dv', '总热', 'ΣEnum', 'Σabs(Enum)', '限值')
for r in cycles + windows:
    if r['sectors'] == '96' and (r['case'] == 'slide' or standard(r) and
            (r['case'] == 'stick' or (r['case'] == 'reversal' and r['start_ms'] == '20'))):
        row(r['case'], r['hz'], *(f'{float(r[k]):.5g}' for k in
            ('df_J', 'dv_J', 'heat_J', 'enum_J', 'abs_enum_J', 'limit_J' if 'limit_J' in r else 'enum_limit_J')))
print()
for label, data in [('闭合循环', cycles), ('非闭合窗（去重）', windows)]:
    if any(r['enum_ok'] != 'true' for r in data):
        gate_failures.append(label)
    print(f"- {label}绝对残差超限：{sum(r['enum_ok'] != 'true' for r in data)}/{len(data)}。")
stick = max(abs(float(r['df_J'])) for r in cycles if r['case'] == 'stick')
slide = defaultdict(list)
for r in cycles:
    if r['case'] == 'slide':
        slide[r['sectors']].append((int(r['hz']), float(r['abs_enum_J'])))
traces = [[v for _, v in sorted(trace)] for trace in slide.values()]
rising = sum(any(y > x for x, y in zip(t, t[1:])) for t in traces)
print(f'- 纯黏着循环最大绝对 Df {stick:.3g} J；滑动循环按频率加密，绝对残差中途上升的点数组：{rising}/{len(traces)}，'
      f'8 kHz 低于 1 kHz：{sum(t[-1] < t[1] for t in traces)}/{len(traces)}。')
normal = max(float(r['max_normal_rel_err']) for r in conv + cases)
static = max(abs(float(r[k])) for r in cases if r['case'] == 'static' for k in ('fx_N', 'fy_N'))
negative = sum(min(float(r[k]) for k in ('df_J', 'dv_J', 'heat_J')) < 0 for r in cycles + windows + cases)
print(f'- 整轮法向最大相对误差 {normal:.3g}（台架另逐步断言每条有效 lane ≤ 1e−5）；静态窗最大切向分量 {static:.3g} N；循环及窗口 Df、Dv 或总热为负：{negative} 条。')
print('\n### 验证缺口\n')
print('B 收敛采集失败，无完整对照；最细网格不等于已收敛。周期判据只检查可观测量，不直接验证各材料点状态。'
      '台架不提供独立实测曲线、整车制动距离（仅抱死代理）、i5-2500 性能和整场帧时间，不能据此放行。')
if normal > 1e-5 or static != 0 or negative or stick != 0:
    gate_failures.append('法向、静态或耗散')
if gate_failures:
    sys.exit('数值门槛未通过：' + '、'.join(gate_failures))
