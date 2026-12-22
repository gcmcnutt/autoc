#!/usr/bin/env python3
"""flight_envelope.py — Latest-gen airframe G-load, regime work & command distribution.

Consolidates g_load + regime_control + per_axis_aggressiveness into a single 2x2 snapshot
from the already-fetched latest-gen tick CSV (zero extra dmp fetches):

  1. Load factor n (g) log histogram + key exceedances (4g, 6g, 8g, 10g)
  2. Load vs airspeed (v² mechanism: mean n vs ∝v² + twin-axis mean |pitch cmd|)
  3. Continuous control work vs target distance (bank |Δ(pt,rl)|, throttle |Δth|, |ω| deg/s)
  4. Per-axis command slew |Δout| & amplitude |out| across scenarios (p50 / IQR / p95)

Usage:
  flight_envelope.py <tick.csv> --label NAME --gen N -o out.png
"""
import argparse
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ACCEL_SCALE_G = 8.0
CRUISE_MPS = 13.0
GYRO_SCALE = 6.0
PEAK_SEEN_G = 11.2


def within_delta(v, scen):
    o = np.full(len(v), np.nan)
    for s in np.unique(scen):
        m = np.where(scen == s)[0]
        if len(m) > 1:
            o[m[1:]] = np.diff(v[m])
    return o


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("tick_csv")
    ap.add_argument("--label", required=True)
    ap.add_argument("--gen", type=int, required=True)
    ap.add_argument("-o", "--out", required=True)
    a = ap.parse_args()

    d = np.genfromtxt(a.tick_csv, delimiter=",", names=True, dtype=None, encoding="utf-8")
    cols = d.dtype.names
    for need in ("dist", "out_pt", "out_rl", "out_th", "gyrP", "gyrQ", "gyrR", "acZ"):
        if need not in cols:
            print(f"flight_envelope: tick CSV lacks '{need}'", file=sys.stderr)
            return 1

    scen = d["scenario"] if "scenario" in cols else np.zeros(len(d["dist"]), dtype=int)
    n = -d["acZ"] * ACCEL_SCALE_G
    vel = d["vel"] * CRUISE_MPS if "vel" in cols else None
    pt, rl, th = d["out_pt"], d["out_rl"], d["out_th"]

    dpt = within_delta(pt, scen)
    drl = within_delta(rl, scen)
    dth = within_delta(th, scen)
    bank_rate = np.hypot(dpt, drl)
    thr_rate = np.abs(dth)
    om = np.degrees(np.sqrt(
        (d["gyrP"] * GYRO_SCALE) ** 2
        + (d["gyrQ"] * GYRO_SCALE) ** 2
        + (d["gyrR"] * GYRO_SCALE) ** 2
    ))

    # Per-scenario slew & amplitude stats (294 scenarios)
    u_scen = np.unique(scen)
    sc_slew = {k: [] for k in ("pitch", "roll", "throttle")}
    sc_amp = {k: [] for k in ("pitch", "roll", "throttle")}
    for s in u_scen:
        m = scen == s
        if m.sum() < 2:
            continue
        sc_slew["pitch"].append(float(np.mean(np.abs(np.diff(pt[m])))))
        sc_slew["roll"].append(float(np.mean(np.abs(np.diff(rl[m])))))
        sc_slew["throttle"].append(float(np.mean(np.abs(np.diff(th[m])))))
        sc_amp["pitch"].append(float(np.mean(np.abs(pt[m]))))
        sc_amp["roll"].append(float(np.mean(np.abs(rl[m]))))
        sc_amp["throttle"].append(float(np.mean(np.abs(th[m]))))

    fig, axs = plt.subplots(2, 2, figsize=(15, 10))

    # --- Panel 1: G-load distribution + exceedance callout ---
    ax = axs[0, 0]
    ax.hist(n, bins=140, color="#3b6fb6", alpha=0.88)
    ax.set_yscale("log")
    for q, c in ((50, "#2a9d3f"), (95, "#e07b1a"), (99.9, "#c0504d")):
        v = np.percentile(n, q)
        ax.axvline(v, color=c, ls="--", lw=1.2, label=f"p{q} = {v:+.2f} g")
    ax.axvline(n.max(), color="k", ls="-", lw=1.1, label=f"max = {n.max():+.2f} g")
    ax.axvline(PEAK_SEEN_G, color="#7a2fb0", ls=":", lw=1.5, label=f"{PEAK_SEEN_G} g ref")
    exc_lines = [f"≥ {t:>2}g: {100.0 * float((n >= t).mean()):.3f}%" for t in (4, 6, 8, 10)]
    ax.text(0.02, 0.96, "\n".join(exc_lines), transform=ax.transAxes,
            va="top", ha="left", fontsize=8.5, family="monospace",
            bbox=dict(boxstyle="round,pad=0.35", fc="white", ec="gray", alpha=0.88))
    ax.set_title("1. Structural load factor n = −acZ (log ticks)", fontsize=10)
    ax.set_xlabel("load factor n (g)")
    ax.set_ylabel("ticks (log)")
    ax.legend(fontsize=8, loc="upper right")
    ax.grid(alpha=0.3)

    # --- Panel 2: Load vs airspeed (v² mechanism) ---
    ax = axs[0, 1]
    if vel is not None:
        edges = np.unique(np.percentile(vel, np.linspace(0, 100, 13)))
        ctr, mn, mp = [], [], []
        for lo, hi in zip(edges[:-1], edges[1:]):
            m = (vel >= lo) & (vel < hi)
            if m.sum() < 50:
                continue
            ctr.append(0.5 * (lo + hi))
            mn.append(float(np.mean(n[m])))
            mp.append(float(np.mean(np.abs(pt[m]))))
        ctr, mn = np.array(ctr), np.array(mn)
        if len(ctr) >= 3:
            ax.plot(ctr, mn, marker="o", color="#c0504d", lw=1.8, label="mean load factor (g)")
            i0 = len(ctr) // 2
            ax.plot(ctr, mn[i0] * (ctr / ctr[i0]) ** 2, ls="--", color="#888",
                    label="∝ v² (constant Cl)")
            a2 = ax.twinx()
            a2.plot(ctr, mp, marker="s", ls=":", color="#3b6fb6", lw=1.5,
                    label="mean |pitch cmd| (right)")
            a2.set_ylabel("mean |pitch cmd|", color="#3b6fb6")
            a2.tick_params(axis="y", labelcolor="#3b6fb6")
            h1, l1 = ax.get_legend_handles_labels()
            h2, l2 = a2.get_legend_handles_labels()
            ax.legend(h1 + h2, l1 + l2, fontsize=8, loc="upper left")
        else:
            ax.text(0.5, 0.5, "insufficient speed spread", ha="center", va="center",
                    transform=ax.transAxes)
    ax.set_title("2. Load vs airspeed (high-G from speed vs stick)", fontsize=10)
    ax.set_xlabel("airspeed (m/s)")
    ax.set_ylabel("mean load factor (g)")
    ax.grid(alpha=0.3)

    # --- Panel 3: Continuous control work vs target distance ---
    ax = axs[1, 0]
    dist = d["dist"]
    edges = np.unique(np.percentile(dist, np.linspace(0, 100, 13)))
    ctr, sb, st_, so = [], [], [], []
    for lo, hi in zip(edges[:-1], edges[1:]):
        m = (dist >= lo) & (dist < hi)
        if m.sum() < 20:
            continue
        ctr.append(0.5 * (lo + hi))
        sb.append(float(np.nanmean(bank_rate[m])))
        st_.append(float(np.nanmean(thr_rate[m])))
        so.append(float(np.mean(om[m])))
    ax.plot(ctr, sb, marker="o", color="#3b6fb6", lw=1.8, label="bank |Δ(pt,rl)|")
    ax.plot(ctr, st_, marker="o", color="#2a9d3f", lw=1.8, label="throttle |Δth|")
    ax.set_title("3. Control effort & body rate vs target distance", fontsize=10)
    ax.set_xlabel("target distance (m)")
    ax.set_ylabel("mean |Δout| per tick")
    ax.set_ylim(bottom=0)
    ax.grid(alpha=0.3)
    a2 = ax.twinx()
    a2.plot(ctr, so, marker="s", ls=":", color="dimgray", lw=1.5, label="|ω| deg/s (right)")
    a2.set_ylabel("|ω| = |(p,q,r)| (deg/s)", color="dimgray")
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = a2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, fontsize=8, loc="upper left")

    # --- Panel 4: Per-axis slew & amplitude distribution across scenarios ---
    ax = axs[1, 1]
    axes_names = ["pitch", "roll", "throttle"]
    axis_colors = ["tab:red", "tab:blue", "tab:green"]
    y_pos = np.arange(len(axes_names))
    h = 0.34
    for idx, (axname, col) in enumerate(zip(axes_names, axis_colors)):
        sv = np.array(sc_slew[axname])
        av = np.array(sc_amp[axname])
        s50, s95 = np.percentile(sv, [50, 95])
        a50, a95 = np.percentile(av, [50, 95])
        ax.barh(idx + h / 2, s50, height=h, color=col, alpha=0.85)
        ax.plot([np.percentile(sv, 5), s95], [idx + h / 2, idx + h / 2], color="k", lw=1.4)
        ax.text(s95 + 0.015, idx + h / 2, f"slew {s50:.3f} (p95 {s95:.3f})",
                va="center", fontsize=8.5)
        ax.barh(idx - h / 2, a50, height=h, color=col, alpha=0.35, edgecolor=col, hatch="//")
        ax.plot([np.percentile(av, 5), a95], [idx - h / 2, idx - h / 2], color="k", lw=1.4)
        ax.text(a95 + 0.015, idx - h / 2, f"|out| {a50:.3f} (p95 {a95:.3f})",
                va="center", fontsize=8.5)
    ax.axvline(0.27, color="gray", ls="--", lw=0.9, label="027 slew ref 0.27")
    ax.axvline(0.67, color="gray", ls=":", lw=0.9, label="027 |out| ref 0.67")
    ax.set_yticks(y_pos)
    ax.set_yticklabels(axes_names, fontsize=10)
    ax.set_xlim(0, 1.05)
    ax.set_xlabel("per-scenario mean (solid = <|Δout|> slew, hatched = <|out|> amplitude; bars = p50, lines = p05..p95)")
    ax.set_title(f"4. Per-axis command summary ({len(u_scen)} scenarios)", fontsize=10)
    ax.legend(fontsize=8, loc="lower right")
    ax.grid(alpha=0.3, axis="x")

    fig.suptitle(
        f"{a.label} — Flight Envelope & Control Snapshot, gen {a.gen} "
        f"(n p50/p95 {np.percentile(n, 50):+.2f}/{np.percentile(n, 95):+.2f} g, "
        f"max {n.max():+.2f} g, |ω| {np.mean(om):.0f}°/s)",
        fontsize=12,
    )
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    fig.savefig(a.out, dpi=110)
    print(f"wrote {a.out}")
    print(f"  n: p50 {np.percentile(n, 50):+.2f}  p95 {np.percentile(n, 95):+.2f}  "
          f"p99.9 {np.percentile(n, 99.9):+.2f}  max {n.max():+.2f} g  |  "
          f"slew pt/rl/th {np.mean(sc_slew['pitch']):.3f}/{np.mean(sc_slew['roll']):.3f}/{np.mean(sc_slew['throttle']):.3f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
