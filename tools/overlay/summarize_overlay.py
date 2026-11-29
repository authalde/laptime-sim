#!/usr/bin/env python3
"""Calibrate the overlay bars against the OCR readings and summarise driving behaviour.

    python summarize_overlay.py out_dir/summary.md clip1.csv clip2.csv ...

For each clip: bar-vs-OCR calibration error, time shares, torque statistics and the throttle-to-torque map.
Also writes <clip>_series.csv next to each input: 25 Hz series, torque from OCR where read, else calibrated bars.
"""
import csv, sys, os
import numpy as np

WHEELS = ['FL', 'FR', 'RL', 'RR']


def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


LIMITS = {'thr': (0, 100), 'brk': (0, 100), 'hyd': (0, 200), 'FL': (-30, 30), 'FR': (-30, 30), 'RL': (-30, 30), 'RR': (-30, 30)}


def clean(name, val):
    """Drop impossible OCR readings. The OCR sometimes glues a stray '5' in front of the brake position
    (570 for 70 %, 5100 for 100 %); remove it if that gives a valid value."""
    val = val.copy()
    lo, hi = LIMITS[name]
    for i, v in enumerate(val):
        if np.isnan(v) or lo <= v <= hi:
            continue
        text = str(int(v))
        val[i] = float(text[1:]) if name == 'brk' and text.startswith('5') and len(text) > 1 and lo <= float(text[1:]) <= hi else np.nan
    return val


def fit(px, val):
    """Least-squares px -> value, repeated without outliers (more than 3 robust sigmas away)."""
    ok = ~np.isnan(val)
    if ok.sum() < 20:
        return None
    keep = ok.copy()
    for _ in range(3):
        A = np.vstack([px[keep], np.ones(keep.sum())]).T
        slope, offset = np.linalg.lstsq(A, val[keep], rcond=None)[0]
        resid_all = val - (slope * px + offset)
        sigma = max(1.4826 * np.median(np.abs(resid_all[keep] - np.median(resid_all[keep]))), 0.3)
        keep = ok & (np.abs(resid_all) <= 3 * sigma)
    return slope, offset, resid_all[keep], int(ok.sum() - keep.sum())


def summarise(path):
    d = load(path)
    for name in LIMITS:
        d[f'{name}_ocr'] = clean(name, d[f'{name}_ocr'])
    n = len(d['t'])
    lines = [f'## {os.path.basename(path)}  ({n} frames, {d["t"][-1]:.1f} s)', '']
    series = {'t': d['t']}

    # --- calibration of the bars against OCR
    lines += ['| Signal | readings | rejected | scale | offset | residual std | within 1 unit |', '|---|---|---|---|---|---|---|']
    cal = {}
    for name, unit in [(w, 'Nm') for w in WHEELS] + [('thr', '%'), ('brk', '%'), ('hyd', 'bar')]:
        res = fit(d[f'{name}_px'], d[f'{name}_ocr'])
        if res is None:
            lines.append(f'| {name} | too few | | | | | |')
            continue
        slope, offset, resid, rejected = res
        cal[name] = (slope, offset)
        lines.append(f'| {name} [{unit}] | {len(resid)} | {rejected} | {slope:.3f} {unit}/px | {offset:+.2f} | {resid.std():.2f} | {100 * (np.abs(resid) <= 1).mean():.0f} % |')
    lines.append('')

    # --- merged series: OCR where read, else calibrated bars
    for name in WHEELS + ['thr', 'brk', 'hyd']:
        est = d[f'{name}_px'] * cal[name][0] + cal[name][1] if name in cal else np.full(n, np.nan)
        merged = np.where(np.isnan(d[f'{name}_ocr']), est, d[f'{name}_ocr'])
        series[name] = merged
    thr, brk, hyd = series['thr'], series['brk'], series['hyd']
    tq = np.vstack([series[w] for w in WHEELS]).T

    # --- statistics
    driving, braking = thr > 5, brk > 5
    lines += [f'- throttle above 5 %: {100 * driving.mean():.0f} % of the time, braking above 5 %: {100 * braking.mean():.0f} %, '
              f'neither: {100 * ((~driving) & (~braking)).mean():.0f} %',
              f'- peak torque per wheel (read numbers only) {", ".join(f"{w} {np.nanmax(d[w + '_ocr']):.1f}" for w in WHEELS)} Nm; '
              f'peak regen {", ".join(f"{w} {np.nanmin(d[w + '_ocr']):.1f}" for w in WHEELS)} Nm',
              f'- peak hydraulic pressure {np.nanmax(hyd):.0f} bar']
    pos = np.clip(tq, 0, None)
    tot = pos.sum(1)
    on = tot > 8
    lines.append(f'- front share of drive torque: {100 * (pos[on, 0] + pos[on, 1]).sum() / tot[on].sum():.0f} %; '
                 f'mean |FL-FR| {np.abs(tq[on, 0] - tq[on, 1]).mean():.1f} Nm, mean |RL-RR| {np.abs(tq[on, 2] - tq[on, 3]).mean():.1f} Nm')
    lines += ['', '### Throttle to torque (mean per wheel, driving frames)', '', '| throttle | frames | FL | FR | RL | RR | sum of four [Nm] |', '|---|---|---|---|---|---|---|']
    for lo in range(0, 100, 10):
        sel = (thr >= lo) & (thr < lo + 10 + (1 if lo == 90 else 0)) & (brk < 5)
        if sel.sum() < 10:
            continue
        m = tq[sel].mean(0)
        lines.append(f'| {lo}-{lo + 10} % | {sel.sum()} | ' + ' | '.join(f'{x:.1f}' for x in m) + f' | {m.sum():.1f} |')
    lines.append('')

    out = os.path.splitext(path)[0] + '_series.csv'
    with open(out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t', 'throttle_pct', 'brake_pct', 'hyd_bar'] + [f'torque_{x}_Nm' for x in WHEELS])
        for i in range(n):
            w.writerow([f'{series["t"][i]:.2f}', f'{thr[i]:.1f}', f'{brk[i]:.1f}', f'{hyd[i]:.1f}'] + [f'{tq[i, j]:.1f}' for j in range(4)])
    return lines


if __name__ == '__main__':
    summary, clips = sys.argv[1], sys.argv[2:]
    text = ['# Overlay summary', '', 'Generated by tools/overlay/summarize_overlay.py from the onboard videos.', '']
    for c in clips:
        text += summarise(c)
    with open(summary, 'w') as f:
        f.write('\n'.join(text) + '\n')
    print('\n'.join(text))
