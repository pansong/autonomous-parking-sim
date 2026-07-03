#!/usr/bin/env python3
"""Join the kinematic baseline sweep with the NSS-plant sweep into the
manuscript A/B table (closed-loop plant comparison, PyNSSM-Parking sec V-E).

  python3 tools/ab_table.py [--base tools/results/sweep_baseline_local.csv]
                            [--nss tools/results/sweep_nss.csv]
                            [--out <dir>]

Writes <out>/sim_ab_table.csv (per-cell join) + <out>/sim_ab_summary.md
(aggregates + the per-cell markdown table).
"""
import argparse, csv, io, math, os, statistics as st

def read_sweep(path):
    rows = {}
    for ln in open(path, encoding='utf-8'):
        if not ln.startswith('SWEEP ') or ln.startswith('SWEEP id,'):
            continue
        f = ln[6:].strip().split(',')
        # id,barrierOn,type,dir,tier,skew,solved,mode,cusps,minClearCm,goalErrCm,ms[,durationS]
        rows[f[0]] = {
            'barrier': f[1] == 'true', 'type': f[2], 'dir': f[3], 'tier': f[4],
            'solved': f[6] == 'true', 'mode': f[7], 'cusps': f[8],
            'clear': float(f[9]) if f[9] else None,
            'goal': float(f[10]) if f[10] else None,
            'dur': float(f[12]) if len(f) > 12 and f[12] else None,
        }
    return rows

ap = argparse.ArgumentParser()
ap.add_argument('--base', default='tools/results/sweep_baseline_local.csv')
ap.add_argument('--nss', default='tools/results/sweep_nss.csv')
ap.add_argument('--out', default='tools/results')
ap.add_argument('--tag', default='sim_ab', help='output file prefix (e.g. sim_ab_ext)')
a = ap.parse_args()

base, nss = read_sweep(a.base), read_sweep(a.nss)
ids = sorted(base.keys() | nss.keys())
os.makedirs(a.out, exist_ok=True)

# ---- per-cell CSV ----
with open(os.path.join(a.out, f'{a.tag}_table.csv'), 'w', newline='') as fh:
    w = csv.writer(fh)
    w.writerow(['id', 'type', 'dir', 'tier', 'barrier',
                'kin_solved', 'kin_mode', 'kin_cusps', 'kin_clear_cm', 'kin_goal_cm',
                'nss_solved', 'nss_mode', 'nss_cusps', 'nss_clear_cm', 'nss_goal_cm', 'nss_dur_s'])
    for i in ids:
        b, n = base.get(i), nss.get(i)
        w.writerow([i, (b or n)['type'], (b or n)['dir'], (b or n)['tier'], (b or n)['barrier'],
                    b and b['solved'], b and b['mode'], b and b['cusps'],
                    b and b['clear'], b and b['goal'],
                    n and n['solved'], n and n['mode'], n and n['cusps'],
                    n and n['clear'], n and n['goal'], n and n['dur']])

# ---- aggregates + markdown ----
both = [i for i in ids if base.get(i, {}).get('solved') and nss.get(i, {}).get('solved')]
kin_solved = sum(1 for i in ids if base.get(i, {}).get('solved'))
nss_solved = sum(1 for i in ids if nss.get(i, {}).get('solved'))
nss_drop = [i for i in ids if base.get(i, {}).get('solved') and not nss.get(i, {}).get('solved')]

def fmt(v, nd=1):
    return '-' if v is None else f'{v:.{nd}f}'

def axis_of(cid):
    if cid.endswith('_jp') or cid.endswith('_jm'): return 'jitter'
    if cid.endswith('_tp'): return 'tighter'
    if cid.endswith('_tm'): return 'looser'
    if '_s5' in cid or '_s-5' in cid: return 'skew'
    return 'core'

out = io.StringIO()
out.write('# Closed-loop plant A/B: kinematic bicycle vs NSS (36-cell deterministic sweep)\n\n')
out.write(f'- cells: {len(ids)}; planner-solved: kinematic {kin_solved}, NSS {nss_solved} '
          f'(the PLAN is identical — kinematic drive-gate; "solved" differs only if the NSS '
          f'EXECUTION was rejected)\n')
if nss_drop:
    out.write(f'- cells solved kinematically but not under NSS execution: {", ".join(nss_drop)}\n')
if both:
    gk = [base[i]['goal'] for i in both]; gn = [nss[i]['goal'] for i in both]
    ck = [base[i]['clear'] for i in both]; cn = [nss[i]['clear'] for i in both]
    out.write(f'- goal error (cm) over the {len(both)} co-solved cells: '
              f'kinematic mean {st.mean(gk):.2f} / median {st.median(gk):.2f} / max {max(gk):.2f}; '
              f'NSS mean {st.mean(gn):.2f} / median {st.median(gn):.2f} / max {max(gn):.2f}\n')
    out.write(f'- driven min-clearance (cm): kinematic mean {st.mean(ck):.1f} / min {min(ck):.1f}; '
              f'NSS mean {st.mean(cn):.1f} / min {min(cn):.1f}\n')
    floor = [i for i in both if nss[i]['clear'] is not None and nss[i]['clear'] < 20]
    out.write(f'- NSS cells under the 20 cm ultrasonic floor: {len(floor)}'
              f'{" (" + ", ".join(floor) + ")" if floor else ""}\n')
    mode_flips = [i for i in both if base[i]['mode'] != nss[i]['mode']]
    out.write(f'- execution-mode flips (closed-loop controller upgrade on stop cells): {len(mode_flips)}\n')
# per-axis aggregate (extended grids)
axes = sorted({axis_of(i) for i in ids})
if len(axes) > 1:
    out.write('\n## Per-axis aggregate (co-solved cells)\n\n')
    out.write('| axis | cells | co-solved | NSS goal mean/max (cm) | NSS clear mean/min (cm) | <20cm floor |\n|---|---|---|---|---|---|\n')
    for ax in ['core', 'skew', 'jitter', 'tighter', 'looser']:
        if ax not in axes: continue
        axids = [i for i in ids if axis_of(i) == ax]
        co = [i for i in axids if base.get(i, {}).get('solved') and nss.get(i, {}).get('solved')]
        if not co:
            out.write(f'| {ax} | {len(axids)} | 0 | - | - | - |\n'); continue
        g = [nss[i]['goal'] for i in co]; c = [nss[i]['clear'] for i in co]
        fl = sum(1 for i in co if nss[i]['clear'] is not None and nss[i]['clear'] < 20)
        out.write(f'| {ax} | {len(axids)} | {len(co)} | {st.mean(g):.1f} / {max(g):.1f} '
                  f'| {st.mean(c):.1f} / {min(c):.1f} | {fl} |\n')

out.write('\n| cell | tier | barrier | kin mode/cusps | kin clear | kin goal | '
          'nss mode/cusps | nss clear | nss goal | nss dur (s) |\n')
out.write('|---|---|---|---|---|---|---|---|---|---|\n')
for i in ids:
    b, n = base.get(i), nss.get(i)
    bs = f"{b['mode']}/{b['cusps']}" if b and b['solved'] else 'no-path'
    ns = f"{n['mode']}/{n['cusps']}" if n and n['solved'] else 'no-path'
    out.write(f"| {i} | {(b or n)['tier']} | {'on' if (b or n)['barrier'] else 'off'} "
              f"| {bs} | {fmt(b and b['clear'])} | {fmt(b and b['goal'], 2)} "
              f"| {ns} | {fmt(n and n['clear'])} | {fmt(n and n['goal'], 2)} | {fmt(n and n['dur'])} |\n")

text = out.getvalue()
open(os.path.join(a.out, f'{a.tag}_summary.md'), 'w').write(text)
print(text)
