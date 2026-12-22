#!/usr/bin/env python3
"""control_dynamics.py — Flight calmness, PIO spectrum, slew & saturation over generations.

Consolidates pitch_cycle_progress + per_axis_time_series + dynamics_progress into a single
3x2 evolution dashboard from ONE parallel cached stride-N `dmp-dump --csv-only` sweep:

  1. Pitch-rate RMS (deg/s) vs flight reference band
  2. Roll-rate RMS (deg/s)
  3. Pitch PIO power share (2-3 Hz & 3-5 Hz, %) vs flight band
  4. Roll PIO power share (3-5 Hz, %) vs flight reference
  5. Mean control slew <|Δout|> per tick (pitch / roll / throttle)
  6. Command saturation (% |out| > 0.9) & pitch/roll sign flips/s

Usage:
  control_dynamics.py --run s3://autoc-m2/<run>/ --gens 1-N --stride 5 -i autoc-tracker.ini \
      --tick-sec 0.05 --label NAME --total-gens 800 [--cache FILE] [--ref LABEL:CACHE] -o out.png
"""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import csv
import math
import os
import subprocess
import sys
from collections import defaultdict

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DMP = os.path.join(REPO, "build", "dmp-dump")
GYRO_SCALE = 6.0
COLS = [
    "gen", "q_rms", "p_rms", "pt_23", "pt_35", "rl_35",
    "pt_dctrl", "rl_dctrl", "th_dctrl",
    "pt_cap", "rl_cap", "th_cap", "pt_flips", "rl_flips", "n",
]


def welch_share(x, lo, hi, fs, nseg=128):
    x = np.asarray(x, float) - np.mean(x)
    if len(x) < 64:
        return float("nan")
    nseg = min(nseg, (len(x) // 2) * 2)
    w = np.hanning(nseg)
    segs = [x[i:i + nseg] * w for i in range(0, len(x) - nseg + 1, nseg // 2)]
    P = np.mean([np.abs(np.fft.rfft(s)) ** 2 for s in segs], axis=0)
    fr = np.fft.rfftfreq(nseg, 1.0 / fs)
    tot = P[fr > 0.25].sum()
    return 100.0 * P[(fr >= lo) & (fr < hi)].sum() / tot if tot > 0 else float("nan")


def summarize_csv(text, fs):
    r = csv.reader(text.splitlines())
    try:
        h = next(r)
    except StopIteration:
        return None
    first, last = {}, {}
    for i, name in enumerate(h):
        first.setdefault(name, i)
        last[name] = i
    need = ["scenario", "out_pt", "out_rl", "out_th", "gyrQ", "gyrP"]
    if any(c not in first for c in need):
        return None
    iS = first["scenario"]
    iP, iR, iT = first["out_pt"], first["out_rl"], first["out_th"]
    iQ, iRP = last["gyrQ"], last["gyrP"]

    sc = defaultdict(list)
    for row in r:
        if len(row) < len(h):
            continue
        sc[int(row[iS])].append((
            float(row[iP]), float(row[iR]), float(row[iT]),
            float(row[iQ]), float(row[iRP]),
        ))

    acc = defaultdict(list)
    for rows in sc.values():
        A = np.array(rows, dtype=float)
        if len(A) < 40:
            continue
        pt, rl, th = A[:, 0], A[:, 1], A[:, 2]
        q = np.degrees(A[:, 3] * GYRO_SCALE)
        rp = np.degrees(A[:, 4] * GYRO_SCALE)
        dur = len(A) / fs

        acc["q_rms"].append(float(np.sqrt(np.mean(q ** 2))))
        acc["p_rms"].append(float(np.sqrt(np.mean(rp ** 2))))
        acc["pt_23"].append(welch_share(q, 2.0, 3.0, fs))
        acc["pt_35"].append(welch_share(q, 3.0, 5.0, fs))
        acc["rl_35"].append(welch_share(rp, 3.0, 5.0, fs))

        acc["pt_dctrl"].append(float(np.mean(np.abs(np.diff(pt)))))
        acc["rl_dctrl"].append(float(np.mean(np.abs(np.diff(rl)))))
        acc["th_dctrl"].append(float(np.mean(np.abs(np.diff(th)))))

        acc["pt_cap"].append(100.0 * float(np.mean(np.abs(pt) > 0.9)))
        acc["rl_cap"].append(100.0 * float(np.mean(np.abs(rl) > 0.9)))
        acc["th_cap"].append(100.0 * float(np.mean(np.abs(th) > 0.9)))
        acc["pt_flips"].append(float(np.sum(np.sign(pt[1:]) != np.sign(pt[:-1])) / dur))
        acc["rl_flips"].append(float(np.sum(np.sign(rl[1:]) != np.sign(rl[:-1])) / dur))

    if not acc["q_rms"]:
        return None
    out = {k: float(np.nanmedian(v)) for k, v in acc.items()}
    out["n"] = len(acc["q_rms"])
    return out


def load_cache(path):
    data = {}
    if path and os.path.exists(path):
        with open(path) as f:
            for row in csv.DictReader(f):
                data[int(row["gen"])] = {
                    k: float(row[k]) if (k in row and row[k] != "") else math.nan
                    for k in COLS[1:]
                }
    return data


def save_cache(path, data):
    if not path:
        return
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(COLS)
        for g in sorted(data):
            w.writerow([g] + [f"{data[g][k]:.5f}" for k in COLS[1:]])
    os.replace(tmp, path)


def _fetch_gen(run, gen, config, fs):
    out = subprocess.run([DMP, run, "--gen", str(gen), "--csv-only", "-i", config],
                         capture_output=True, text=True)
    if out.returncode != 0:
        return gen, None, out.stderr.strip()[:120]
    s = summarize_csv(out.stdout, fs)
    if s is None:
        return gen, None, "no usable tick data"
    return gen, s, None


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--run", required=True)
    p.add_argument("--gens", required=True)
    p.add_argument("--stride", type=int, default=5)
    p.add_argument("-i", "--config", default="autoc.ini")
    p.add_argument("--tick-sec", type=float, default=0.05)
    p.add_argument("--label", default="run")
    p.add_argument("--total-gens", type=int, default=800)
    p.add_argument("--cache", default=None)
    p.add_argument("--ref", default=None, help="LABEL:CACHE.csv of a reference run (dashed)")
    p.add_argument("--workers", type=int, default=4)
    p.add_argument("-o", "--out", required=True)
    a = p.parse_args()

    fs = 1.0 / a.tick_sec
    g0, g1 = (int(x) for x in a.gens.split("-"))
    wanted = list(range(g0, g1 + 1, a.stride))
    if wanted[-1] != g1:
        wanted.append(g1)

    data = load_cache(a.cache)
    todo = [g for g in wanted if g not in data]
    print(f"{len(wanted)} gens requested, {len(todo)} to fetch ({len(wanted) - len(todo)} cached)")

    if todo:
        done = 0
        with ThreadPoolExecutor(max_workers=max(1, a.workers)) as ex:
            futs = [ex.submit(_fetch_gen, a.run, g, a.config, fs) for g in todo]
            for fut in as_completed(futs):
                g, s, err = fut.result()
                done += 1
                if s is None:
                    print(f"  [{done}/{len(todo)}] gen {g}: SKIP {err}", file=sys.stderr)
                    continue
                data[g] = s
                if done == len(todo) or done % 10 == 0:
                    print(f"  [{done}/{len(todo)}] gen {g}: qRMS {s['q_rms']:.0f} pRMS {s['p_rms']:.0f} "
                          f"2-3Hz {s['pt_23']:.0f}% r35 {s['rl_35']:.0f}% "
                          f"slew {s['pt_dctrl']:.3f}/{s['rl_dctrl']:.3f}/{s['th_dctrl']:.3f}")
                    save_cache(a.cache, data)
        save_cache(a.cache, data)

    gens = sorted(data)
    if not gens:
        print("nothing to plot", file=sys.stderr)
        return 1

    ref_label, ref = None, {}
    if a.ref:
        ref_label, ref_path = a.ref.split(":", 1)
        ref = load_cache(ref_path)
    rg = sorted(ref)

    fig, axes = plt.subplots(3, 2, figsize=(16, 12), sharex=True)

    def line(ax, key, color, label, style="-", src=data, gg=gens, lw=1.8):
        ys = [src[g].get(key, math.nan) for g in gg]
        if any(not math.isnan(v) for v in ys):
            ax.plot(gg, ys, color=color, linestyle=style, linewidth=lw, label=label)

    # 1. Pitch-rate RMS
    ax = axes[0, 0]
    line(ax, "q_rms", "tab:red", f"{a.label} pitch RMS")
    if ref:
        line(ax, "q_rms", "tab:red", f"{ref_label} (ref)", "--", ref, rg, 1.2)
    ax.axhspan(124, 153, color="tab:red", alpha=0.08, label="043 g488 flight: 124–153 °/s")
    ax.set_title("1. Pitch-rate RMS (body q)", fontsize=10)
    ax.set_ylabel("deg/s")
    ax.set_ylim(bottom=0)
    ax.legend(fontsize=8, loc="upper right")
    ax.grid(alpha=0.3)

    # 2. Roll-rate RMS
    ax = axes[0, 1]
    line(ax, "p_rms", "tab:blue", f"{a.label} roll RMS")
    if ref:
        line(ax, "p_rms", "tab:blue", f"{ref_label} (ref)", "--", ref, rg, 1.2)
    ax.set_title("2. Roll-rate RMS (body p)", fontsize=10)
    ax.set_ylabel("deg/s")
    ax.set_ylim(bottom=0)
    ax.legend(fontsize=8, loc="upper right")
    ax.grid(alpha=0.3)

    # 3. Pitch PIO power share (2-3 Hz & 3-5 Hz)
    ax = axes[1, 0]
    line(ax, "pt_23", "tab:purple", f"{a.label} 2–3 Hz")
    line(ax, "pt_35", "tab:orange", f"{a.label} 3–5 Hz")
    if ref:
        line(ax, "pt_23", "tab:purple", f"{ref_label} 2–3 Hz", "--", ref, rg, 1.2)
    ax.axhspan(31, 63, color="tab:purple", alpha=0.08, label="043 g488 flight 2–3 Hz: 31–63%")
    ax.set_title("3. Pitch PIO band share (Welch PSD)", fontsize=10)
    ax.set_ylabel("share of pitch power (%)")
    ax.set_ylim(0, 80)
    ax.legend(fontsize=8, loc="upper right")
    ax.grid(alpha=0.3)

    # 4. Roll PIO power share (3-5 Hz)
    ax = axes[1, 1]
    line(ax, "rl_35", "tab:orange", f"{a.label} roll 3–5 Hz")
    if ref:
        line(ax, "rl_35", "tab:orange", f"{ref_label} roll 3–5 Hz", "--", ref, rg, 1.2)
    ax.axhline(50, color="tab:orange", alpha=0.35, linestyle=":", label="043 t6 g752 flight: ~50%")
    ax.set_title("4. Roll PIO band share (3–5 Hz)", fontsize=10)
    ax.set_ylabel("share of roll power (%)")
    ax.set_ylim(0, 80)
    ax.legend(fontsize=8, loc="upper right")
    ax.grid(alpha=0.3)

    # 5. Mean control slew |Δout| per tick
    ax = axes[2, 0]
    line(ax, "pt_dctrl", "tab:red", "pitch <|Δout|>")
    line(ax, "rl_dctrl", "tab:blue", "roll <|Δout|>")
    line(ax, "th_dctrl", "tab:green", "throttle <|Δout|>")
    ax.axhline(0.27, color="gray", linestyle="--", linewidth=0.8, alpha=0.6, label="027 ref 0.27")
    ax.set_title("5. Mean command slew per tick (calmness)", fontsize=10)
    ax.set_ylabel("mean |Δout| / tick")
    ax.set_xlabel("generation")
    ax.set_ylim(bottom=0)
    ax.legend(fontsize=8, ncol=2, loc="upper right")
    ax.grid(alpha=0.3)

    # 6. Command saturation (% |out| > 0.9) + sign flips/s
    ax = axes[2, 1]
    line(ax, "pt_cap", "tab:red", "pitch cap %")
    line(ax, "rl_cap", "tab:blue", "roll cap %")
    line(ax, "th_cap", "tab:green", "throttle cap %")
    ax.set_title("6. Command saturation (left) & sign flips/s (right)", fontsize=10)
    ax.set_ylabel("ticks at cap (%) |out|>0.9")
    ax.set_xlabel("generation")
    ax.set_ylim(0, 100)
    ax.grid(alpha=0.3)
    ax2 = ax.twinx()
    line(ax2, "pt_flips", "tab:red", "pitch flips/s", ":", lw=1.4)
    line(ax2, "rl_flips", "tab:blue", "roll flips/s", ":", lw=1.4)
    ax2.set_ylabel("sign flips / s", color="dimgray")
    ax2.set_ylim(bottom=0)
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, fontsize=7.5, ncol=2, loc="upper right")

    for ax in axes.ravel():
        ax.set_xlim(0, a.total_gens)

    last = data[gens[-1]]
    fig.suptitle(
        f"{a.label} — Control Dynamics & PIO Evolution (gen {gens[-1]}: "
        f"pitch RMS {last['q_rms']:.0f}°/s [2–3Hz {last['pt_23']:.0f}%], "
        f"roll RMS {last['p_rms']:.0f}°/s [3–5Hz {last['rl_35']:.0f}%], "
        f"slew {last['pt_dctrl']:.3f}/{last['rl_dctrl']:.3f}/{last['th_dctrl']:.3f}, "
        f"cap {last['pt_cap']:.0f}/{last['rl_cap']:.0f}/{last['th_cap']:.0f}%)",
        fontsize=11.5,
    )
    fig.tight_layout(rect=(0, 0, 1, 0.965))
    fig.savefig(a.out, dpi=110)
    print(f"wrote {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
