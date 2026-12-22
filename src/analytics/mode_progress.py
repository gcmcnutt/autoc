#!/usr/bin/env python3
"""Per-generation M2 mode-competence & lock-loss trend (log-only, #GenDiag).

Consolidates mode_progress + gen_diag's lock-loss breakdown into a 2x3 dashboard:
  1. Target in FOV (avgVis — perception competence)
  2. Track occupancy (avgInRamp — time in streak ramp)
  3. Range to target (avgRngMed + focus Min..P95 band)
  4. Worst blind streak (maxLost in seconds — reacquire failure)
  5. Lock-loss breakdown for focus run (far / angle / over / hull stacked)
  6. Total lock losses (loss_total — focus + compare runs)

Usage:
  python3 src/analytics/mode_progress.py \
    --run focus:logs/autoc-046-t6b-m2-perfect.log \
    --run 046-t5:logs/autoc-046-t5-m2-perfect.log \
    --tick-sec 0.05 --total-gens 800 --variation-ramp 40 \
    -o specs/046-m2-tracking/autoc-046-t6b-m2-perfect_mode_progress.png
"""
import argparse
import re

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

FIELD_RE = re.compile(r"(\w+)=([-\d.]+)")


def parse(path):
    rows = []
    with open(path, errors="replace") as f:
        for line in f:
            if "#GenDiag " not in line:
                continue
            kv = dict(FIELD_RE.findall(line))
            if "gen" not in kv or "avgVis" not in kv:
                continue
            rows.append({k: float(v) for k, v in kv.items()})
    if not rows:
        return None
    rows.sort(key=lambda r: r["gen"])
    keys = ["gen", "avgVis", "avgInRamp", "avgRngMin", "avgRngMed", "avgRngP95",
            "maxLost", "loss_total", "far", "angle", "over", "hull"]
    return {k: np.array([r.get(k, np.nan) for r in rows], dtype=float) for k in keys}


def roll(y, w=11):
    if len(y) < w:
        return y
    pad = w // 2
    yp = np.pad(y, pad, mode="edge")
    return np.array([np.median(yp[i:i + w]) for i in range(len(y))])


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--run", action="append", required=True,
                   help="NAME:logfile (first = focus run; rest = compare overlays)")
    p.add_argument("-o", "--out", required=True)
    p.add_argument("--tick-sec", type=float, default=0.05,
                   help="control-loop cadence (sec/tick) — converts maxLost ticks to seconds")
    p.add_argument("--total-gens", type=int, default=None,
                   help="optional x-axis upper limit (default: auto from data)")
    p.add_argument("--variation-ramp", type=int, default=0,
                   help="optional vertical ramp-step markers every N gens (0 = off)")
    args = p.parse_args()

    runs = []
    for spec in args.run:
        name, _, path = spec.partition(":")
        d = parse(path)
        if d is not None:
            d["maxLost"] = d["maxLost"] * args.tick_sec
            runs.append((name, d))
    if not runs:
        print("no #GenDiag parsed")
        return

    focus_name, focus = runs[0]
    colors = ["tab:blue", "tab:red", "tab:green", "tab:purple", "tab:orange"]

    fig, axs = plt.subplots(2, 3, figsize=(17, 9))
    ax_vis, ax_trk, ax_rng = axs[0]
    ax_lost, ax_brk, ax_tot = axs[1]

    max_g = args.total_gens or max(int(d["gen"][-1]) for _, d in runs)
    if args.variation_ramp > 0:
        for ax in axs.ravel():
            for x in range(args.variation_ramp, max_g + 1, args.variation_ramp):
                ax.axvline(x, color="red", lw=0.4, alpha=0.20)

    # Panels 1, 2, 4, 6: multi-run overlay with rolling median
    for ax, key, title, ylabel in [
        (ax_vis, "avgVis", "1. Target in FOV (perception)", "fraction visible"),
        (ax_trk, "avgInRamp", "2. Track occupancy (in streak ramp)", "fraction in streak"),
        (ax_lost, "maxLost", "4. Worst blind streak (reacquire)", "seconds"),
        (ax_tot, "loss_total", "6. Total lock losses per gen", "loss events"),
    ]:
        for k, (name, d) in enumerate(runs):
            c = colors[k % len(colors)]
            lw = 2.0 if k == 0 else 1.4
            alpha_line = 1.0 if k == 0 else 0.70
            ax.plot(d["gen"], d[key], ".", color=c, alpha=0.14, ms=3)
            ax.plot(d["gen"], roll(d[key]), "-", color=c, lw=lw, alpha=alpha_line, label=name)
        ax.set_title(title, fontsize=10)
        ax.set_ylabel(ylabel)
        ax.set_xlabel("generation")
        ax.legend(fontsize=8)
        ax.grid(alpha=0.3)
        if args.total_gens:
            ax.set_xlim(0, args.total_gens)

    # Panel 3: range (median for all runs + min..p95 band for focus)
    ax_rng.fill_between(focus["gen"], roll(focus["avgRngMin"]), roll(focus["avgRngP95"]),
                        color=colors[0], alpha=0.12, label=f"{focus_name} min..p95")
    for k, (name, d) in enumerate(runs):
        c = colors[k % len(colors)]
        lw = 2.0 if k == 0 else 1.4
        alpha_line = 1.0 if k == 0 else 0.70
        ax_rng.plot(d["gen"], d["avgRngMed"], ".", color=c, alpha=0.14, ms=3)
        ax_rng.plot(d["gen"], roll(d["avgRngMed"]), "-", color=c, lw=lw, alpha=alpha_line,
                    label=f"{name} med ({d['avgRngMed'][-1]:.1f}m)")
    ax_rng.set_title("3. Range to target (m)", fontsize=10)
    ax_rng.set_ylabel("range (m)")
    ax_rng.set_xlabel("generation")
    ax_rng.set_ylim(bottom=0)
    ax_rng.legend(fontsize=8)
    ax_rng.grid(alpha=0.3)
    if args.total_gens:
        ax_rng.set_xlim(0, args.total_gens)

    # Panel 5: lock-loss stacked breakdown for focus run (from gen_diag)
    g = focus["gen"]
    far = np.nan_to_num(focus["far"])
    ang = np.nan_to_num(focus["angle"])
    ovr = np.nan_to_num(focus["over"])
    hul = np.nan_to_num(focus["hull"])
    ax_brk.fill_between(g, 0, far, color="tab:red", alpha=0.60, label=f"far ({int(far[-1])})")
    b1 = far + ang
    ax_brk.fill_between(g, far, b1, color="tab:orange", alpha=0.60, label=f"angle ({int(ang[-1])})")
    b2 = b1 + ovr
    if np.any(ovr > 0):
        ax_brk.fill_between(g, b1, b2, color="tab:olive", alpha=0.65, label=f"over ({int(ovr[-1])})")
    b3 = b2 + hul
    if np.any(hul > 0):
        ax_brk.fill_between(g, b2, b3, color="tab:gray", alpha=0.70, label=f"hull ({int(hul[-1])})")
    ax_brk.plot(g, focus["loss_total"], "k-", lw=1.2, alpha=0.8,
                label=f"total ({int(focus['loss_total'][-1])})")
    ax_brk.set_title(f"5. Lock-loss causes ({focus_name})", fontsize=10)
    ax_brk.set_ylabel("loss events")
    ax_brk.set_xlabel("generation")
    ax_brk.legend(fontsize=8, ncols=2)
    ax_brk.grid(alpha=0.3)
    if args.total_gens:
        ax_brk.set_xlim(0, args.total_gens)

    print("=== final-gen M2 mode competence ===")
    for name, d in runs:
        print(f"  {name:>24} gen{int(d['gen'][-1]):>4}: avgVis {d['avgVis'][-1]:.2f}  "
              f"avgInRamp {d['avgInRamp'][-1]:.2f}  avgRngMed {d['avgRngMed'][-1]:.1f}m "
              f"(p95 {d['avgRngP95'][-1]:.1f}m)  maxLost {d['maxLost'][-1]:.1f}s  "
              f"loss {int(d['loss_total'][-1])}")

    fig.suptitle(f"{focus_name} — M2 mode competence & lock-loss evolution", fontsize=12)
    fig.tight_layout()
    fig.savefig(args.out, dpi=110)
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
