#!/usr/bin/env python3
"""046 — Overshoot-spiral & airmass-compensation progress over generations (dmp-dump-based).

Tracks how the elite handles wind/airmass motion across evolution, with special
attention to Path 0 (StraightAndLevel / oval) overshoot spirals and downwind vs
upwind throttle/airspeed modulation:

  Panel 1 (top-left):  Overshoot spiral % of ticks (track |dhdg/dt| > 65 deg/s
                       while dist > 8 m) — overall, p0 oval, downwind, upwind.
  Panel 2 (top-right): Off-track overshoot orbits per scenario (sum |dhdg|/2pi
                       while dist > 8 m) — p0 oval vs all paths mean.
  Panel 3 (bot-left):  Airmass throttle split — upwind vs downwind mean throttle
                       and ΔThr = uw − dw as wind ramps up.
  Panel 4 (bot-right): Upwind/downwind median vAir, downwind stall margin
                       (vAir p05 vs ~9 m/s HB1 stall floor), and realized wind p90.

Supports incremental --cache and optional --ref LABEL:CACHE_CSV overlay (dashed)
for apples-to-apples comparison against a prior M1/M2 run.
"""
import argparse
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor, as_completed
import csv
import math
import os
import subprocess
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DEFAULT_DMP = os.path.join(REPO, "build", "dmp-dump")

CACHE_FIELDS = [
    "gen",
    "spiral_all_pct", "spiral_p0_pct", "spiral_dw_pct", "spiral_uw_pct",
    "orbits_all", "orbits_p0",
    "dw_thr", "uw_thr", "dw_vair", "uw_vair", "dw_vair_p05",
    "wind_p90", "n_scenarios", "ticks",
]

SPIRAL_RATE_DPS = 65.0
SPIRAL_DIST_M = 8.0
WIND_LEG_THRESH_MPS = 1.0  # |v_hat . wind| > 1.0 m/s (~2 kt) classifies upwind/downwind


def _nan_mean(vals):
    clean = [v for v in vals if v is not None and not math.isnan(v)]
    return float(np.mean(clean)) if clean else float("nan")


def compute_gen_metrics_from_csv_stream(lines, tick_sec=0.05):
    reader = csv.reader(l for l in lines if l and not l.startswith("#"))
    try:
        header = next(reader)
    except StopIteration:
        return None
    idx = {}
    for i, name in enumerate(header):
        idx.setdefault(name, i)
    need = ("scenario", "wN", "wE", "vx", "vy", "vz", "dist", "out_th")
    missing = [c for c in need if c not in idx]
    if missing:
        raise KeyError(f"CSV missing required columns: {missing}")

    iS = idx["scenario"]
    iWN, iWE = idx["wN"], idx["wE"]
    iVX, iVY, iVZ = idx["vx"], idx["vy"], idx["vz"]
    iD, iTH = idx["dist"], idx["out_th"]
    ncols = len(header)

    by_scn = defaultdict(list)
    for row in reader:
        if len(row) < ncols:
            continue
        by_scn[int(row[iS])].append((
            float(row[iWN]), float(row[iWE]),
            float(row[iVX]), float(row[iVY]), float(row[iVZ]),
            float(row[iD]), float(row[iTH]),
        ))

    n_scn = len(by_scn)
    if n_scn == 0:
        return None
    per_path = max(1, n_scn // 6) if n_scn >= 6 and (n_scn % 6 == 0) else n_scn

    spir_all, spir_p0, spir_dw, spir_uw = [], [], [], []
    orb_all, orb_p0 = [], []
    dw_thrs, uw_thrs, dw_vairs, uw_vairs, dw_vp05s = [], [], [], [], []
    wspds = []
    total_ticks = 0
    rad2deg_per_tick = (180.0 / math.pi) / tick_sec

    for s, rows in by_scn.items():
        if len(rows) < 10:
            continue
        total_ticks += len(rows)
        pidx = s // per_path
        arr = np.asarray(rows, dtype=np.float64)
        wn, we = arr[:, 0], arr[:, 1]
        vx, vy, vz = arr[:, 2], arr[:, 3], arr[:, 4]
        dist, thr = arr[:, 5], arr[:, 6]

        wspds.append(float(np.median(np.hypot(wn, we))))

        vair = np.sqrt((vx - wn) ** 2 + (vy - we) ** 2 + vz ** 2)
        hdg = np.unwrap(np.arctan2(vy, vx))
        dh = np.abs(np.diff(hdg))
        dhdt = dh * rad2deg_per_tick
        dhdt = np.append(dhdt, dhdt[-1] if len(dhdt) else 0.0)

        sp_mask = (dhdt > SPIRAL_RATE_DPS) & (dist > SPIRAL_DIST_M)
        off_dh = dh * ((dist[:-1] > SPIRAL_DIST_M) | (dist[1:] > SPIRAL_DIST_M))
        orbits = float(np.sum(off_dh) / (2.0 * math.pi))

        sp_pct = 100.0 * float(np.mean(sp_mask))
        spir_all.append(sp_pct)
        orb_all.append(orbits)
        if pidx == 0:
            spir_p0.append(sp_pct)
            orb_p0.append(orbits)

        vdotw = (vx * wn + vy * we) / np.maximum(1.0, np.hypot(vx, vy))
        dw_m = vdotw > WIND_LEG_THRESH_MPS
        uw_m = vdotw < -WIND_LEG_THRESH_MPS
        if np.sum(dw_m) >= 5:
            spir_dw.append(100.0 * float(np.mean(sp_mask[dw_m])))
            dw_thrs.append(float(np.mean(thr[dw_m])))
            dw_vairs.append(float(np.median(vair[dw_m])))
            if np.sum(dw_m) >= 10:
                dw_vp05s.append(float(np.percentile(vair[dw_m], 5)))
        if np.sum(uw_m) >= 5:
            spir_uw.append(100.0 * float(np.mean(sp_mask[uw_m])))
            uw_thrs.append(float(np.mean(thr[uw_m])))
            uw_vairs.append(float(np.median(vair[uw_m])))

    return {
        "spiral_all_pct": _nan_mean(spir_all),
        "spiral_p0_pct": _nan_mean(spir_p0),
        "spiral_dw_pct": _nan_mean(spir_dw),
        "spiral_uw_pct": _nan_mean(spir_uw),
        "orbits_all": _nan_mean(orb_all),
        "orbits_p0": _nan_mean(orb_p0),
        "dw_thr": _nan_mean(dw_thrs),
        "uw_thr": _nan_mean(uw_thrs),
        "dw_vair": _nan_mean(dw_vairs),
        "uw_vair": _nan_mean(uw_vairs),
        "dw_vair_p05": _nan_mean(dw_vp05s),
        "wind_p90": float(np.percentile(wspds, 90)) if wspds else float("nan"),
        "n_scenarios": n_scn,
        "ticks": total_ticks,
    }


def _fetch_one_gen(job):
    dmp_dump, run_url, gen, ini_path, tick_sec = job
    cmd = [dmp_dump, run_url, "--gen", str(gen), "--csv-only"]
    if ini_path:
        cmd += ["-i", ini_path]
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    try:
        m = compute_gen_metrics_from_csv_stream(proc.stdout, tick_sec=tick_sec)
    finally:
        proc.stdout.close()
        stderr = proc.stderr.read()
        proc.stderr.close()
        rc = proc.wait()
    if rc != 0:
        raise RuntimeError(f"dmp-dump gen {gen} failed: {stderr.strip()}")
    if m is not None:
        m["gen"] = gen
    return gen, m


def load_cache(path):
    data = {}
    if not path or not os.path.exists(path):
        return data
    with open(path) as f:
        for row in csv.DictReader(f):
            try:
                g = int(row["gen"])
            except (KeyError, ValueError):
                continue
            rec = {"gen": g}
            for k in CACHE_FIELDS[1:]:
                if k in ("n_scenarios", "ticks"):
                    rec[k] = int(float(row.get(k, 0)))
                else:
                    try:
                        rec[k] = float(row.get(k, "nan"))
                    except ValueError:
                        rec[k] = float("nan")
            data[g] = rec
    return data


def save_cache(path, data):
    if not path:
        return
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=CACHE_FIELDS)
        w.writeheader()
        for g in sorted(data):
            row = {"gen": g}
            for k in CACHE_FIELDS[1:]:
                v = data[g][k]
                if k in ("n_scenarios", "ticks"):
                    row[k] = int(v)
                else:
                    row[k] = f"{v:.5f}" if not math.isnan(v) else "nan"
            w.writerow(row)
    os.replace(tmp, path)


def parse_gens(spec, stride):
    if "-" in spec:
        lo, hi = spec.split("-", 1)
        lo, hi = int(lo), int(hi)
        gens = list(range(lo, hi + 1, stride))
        if hi not in gens:
            gens.append(hi)
        return gens
    return [int(g) for g in spec.split(",")]


def _nearest_rec(recs, target_gen):
    if not recs:
        return None
    return min(recs, key=lambda r: abs(r["gen"] - target_gen))


def plot_overshoot(records, ref_label, ref_records, label, total_gens, out_path):
    if not records:
        raise RuntimeError("No generation records to plot")
    gens = [r["gen"] for r in records]
    xmax = max(total_gens or 0, max(gens))
    last = records[-1]

    sub = (
        f"g{last['gen']}: spiral all={last['spiral_all_pct']:.1f}% p0={last['spiral_p0_pct']:.1f}% "
        f"dw={last['spiral_dw_pct']:.1f}% | orb p0={last['orbits_p0']:.2f} | "
        f"ΔThr={last['uw_thr'] - last['dw_thr']:+.2f} | dw vAir p05={last['dw_vair_p05']:.1f} m/s"
    )
    if ref_records:
        rm = _nearest_rec(ref_records, last["gen"])
        if rm is not None:
            sub += (
                f"   vs {ref_label} g{rm['gen']}: "
                f"all={rm['spiral_all_pct']:.1f}% p0={rm['spiral_p0_pct']:.1f}% "
                f"dw={rm['spiral_dw_pct']:.1f}% | orb p0={rm['orbits_p0']:.2f} | "
                f"ΔThr={rm['uw_thr'] - rm['dw_thr']:+.2f}"
            )

    fig, axes = plt.subplots(2, 2, figsize=(14.5, 9.2), sharex=True)
    fig.suptitle(
        f"{label} — Overshoot Spirals & Airmass Compensation Across Evolution"
        + (f"  (dashed = {ref_label})" if ref_records else ""),
        fontsize=13, fontweight="bold", y=0.985,
    )
    fig.text(0.5, 0.948, sub, ha="center", va="top", fontsize=9.2, color="#333333")

    def _arr(recs, k):
        return np.array([r[k] for r in recs], dtype=float)

    rg = [r["gen"] for r in ref_records] if ref_records else []

    # Panel 1: Overshoot spiral % (overall, p0 oval, downwind, upwind)
    ax = axes[0, 0]
    ax.plot(gens, _arr(records, "spiral_all_pct"), color="#1f77b4", lw=2.0, label="all paths")
    ax.plot(gens, _arr(records, "spiral_p0_pct"), color="#2ca02c", lw=1.8, label="p0 oval")
    ax.plot(gens, _arr(records, "spiral_dw_pct"), color="#d62728", lw=1.6, label="downwind legs")
    ax.plot(gens, _arr(records, "spiral_uw_pct"), color="#9467bd", lw=1.5, label="upwind legs")
    if ref_records:
        ax.plot(rg, _arr(ref_records, "spiral_all_pct"), color="#1f77b4", lw=1.2, ls="--", alpha=0.55)
        ax.plot(rg, _arr(ref_records, "spiral_p0_pct"), color="#2ca02c", lw=1.2, ls="--", alpha=0.55)
        ax.plot(rg, _arr(ref_records, "spiral_dw_pct"), color="#d62728", lw=1.1, ls="--", alpha=0.50)
        ax.plot(rg, _arr(ref_records, "spiral_uw_pct"), color="#9467bd", lw=1.1, ls="--", alpha=0.45)
    ax.set_title("Overshoot spiral occupancy (|track turn| > 65°/s & dist > 8 m)")
    ax.set_ylabel("% of ticks in spiral (lower = cleaner)")
    ax.set_ylim(0, 30)
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right", fontsize=8.5, ncol=2)

    # Panel 2: Off-track 360° overshoot orbits per scenario (p0 oval vs all paths)
    ax = axes[0, 1]
    ax.plot(gens, _arr(records, "orbits_all"), color="#1f77b4", lw=2.0, label="all paths mean")
    ax.plot(gens, _arr(records, "orbits_p0"), color="#2ca02c", lw=2.0, label="p0 oval")
    if ref_records:
        ax.plot(rg, _arr(ref_records, "orbits_all"), color="#1f77b4", lw=1.2, ls="--", alpha=0.55, label=f"{ref_label} all")
        ax.plot(rg, _arr(ref_records, "orbits_p0"), color="#2ca02c", lw=1.2, ls="--", alpha=0.55, label=f"{ref_label} p0")
    ax.set_title("Off-track overshoot orbits per scenario (Σ|Δhdg|/2π while dist > 8 m)")
    ax.set_ylabel("360° orbits / scenario (lower = cleaner)")
    ax.set_ylim(0, 4.0)
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right", fontsize=8.5)

    # Panel 3: Airmass throttle separation (upwind vs downwind)
    ax = axes[1, 0]
    uw_t = _arr(records, "uw_thr")
    dw_t = _arr(records, "dw_thr")
    ax.plot(gens, uw_t, color="#9467bd", lw=1.8, label="upwind throttle")
    ax.plot(gens, dw_t, color="#d62728", lw=1.8, label="downwind throttle")
    ax.plot(gens, uw_t - dw_t, color="#17becf", lw=2.2, label="ΔThr (upwind − downwind)")
    if ref_records:
        ruw_t = _arr(ref_records, "uw_thr")
        rdw_t = _arr(ref_records, "dw_thr")
        ax.plot(rg, ruw_t, color="#9467bd", lw=1.1, ls="--", alpha=0.50)
        ax.plot(rg, rdw_t, color="#d62728", lw=1.1, ls="--", alpha=0.50)
        ax.plot(rg, ruw_t - rdw_t, color="#17becf", lw=1.3, ls="--", alpha=0.60, label=f"{ref_label} ΔThr")
    ax.axhline(0.0, color="gray", lw=0.8, ls=":")
    ax.set_title("Airmass throttle modulation (+ΔThr = pushes upwind, backs off downwind)")
    ax.set_xlabel("Generation")
    ax.set_ylabel("NN throttle command [-1, +1]")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="lower right", fontsize=8.5, ncol=2)

    # Panel 4: Downwind airspeed / stall margin & wind envelope
    ax = axes[1, 1]
    ax.plot(gens, _arr(records, "uw_vair"), color="#9467bd", lw=1.6, label="upwind vAir med")
    ax.plot(gens, _arr(records, "dw_vair"), color="#d62728", lw=1.8, label="downwind vAir med")
    ax.plot(gens, _arr(records, "dw_vair_p05"), color="#ff7f0e", lw=2.0, label="downwind vAir p05 (stall)")
    ax.plot(gens, _arr(records, "wind_p90"), color="#7f7f7f", lw=1.5, ls="-.", label="realized wind p90")
    if ref_records:
        ax.plot(rg, _arr(ref_records, "uw_vair"), color="#9467bd", lw=1.0, ls="--", alpha=0.45)
        ax.plot(rg, _arr(ref_records, "dw_vair"), color="#d62728", lw=1.1, ls="--", alpha=0.50)
        ax.plot(rg, _arr(ref_records, "dw_vair_p05"), color="#ff7f0e", lw=1.2, ls="--", alpha=0.55)
        ax.plot(rg, _arr(ref_records, "wind_p90"), color="#7f7f7f", lw=1.0, ls="--", alpha=0.40)
    ax.axhline(9.0, color="#c0392b", lw=1.0, ls=":", label="~9 m/s HB1 stall floor")
    ax.set_title("Airmass speed split, downwind stall margin & wind ramp")
    ax.set_xlabel("Generation")
    ax.set_ylabel("Speed (m/s)")
    ax.set_ylim(bottom=0)
    ax.grid(True, alpha=0.3)
    ax.legend(loc="lower right", fontsize=8.0, ncol=2)

    for ax in axes.flat:
        ax.set_xlim(0, xmax)

    fig.tight_layout(rect=[0, 0, 1, 0.925])
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    fig.savefig(out_path, dpi=140)
    plt.close(fig)
    print(f"wrote {out_path}")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--run", required=True, help="S3 run URL (e.g. s3://autoc-m1/<run-id>/)")
    ap.add_argument("--gens", required=True, help="Generation range (e.g. 1-347)")
    ap.add_argument("--stride", type=int, default=5)
    ap.add_argument("-i", "--ini", default="autoc.ini")
    ap.add_argument("--dmp-dump", default=DEFAULT_DMP)
    ap.add_argument("--tick-sec", type=float, default=0.05)
    ap.add_argument("--workers", type=int, default=4, help="Parallel dmp-dump workers (default 4)")
    ap.add_argument("--cache", default=None)
    ap.add_argument("--ref", default=None, help="Optional reference overlay LABEL:CACHE_CSV")
    ap.add_argument("--label", default="run")
    ap.add_argument("--total-gens", type=int, default=None)
    ap.add_argument("-o", "--out", required=True)
    args = ap.parse_args()

    req_gens = parse_gens(args.gens, args.stride)
    cache = load_cache(args.cache)
    to_fetch = [g for g in req_gens if g not in cache]
    print(f"{len(req_gens)} gens requested, {len(to_fetch)} to fetch ({len(req_gens) - len(to_fetch)} cached)",
          flush=True)

    if to_fetch:
        jobs = [(args.dmp_dump, args.run, g, args.ini, args.tick_sec) for g in to_fetch]
        done = 0
        if args.workers > 1 and len(jobs) > 1:
            with ProcessPoolExecutor(max_workers=min(args.workers, len(jobs))) as pool:
                futs = [pool.submit(_fetch_one_gen, j) for j in jobs]
                for fut in as_completed(futs):
                    g, m = fut.result()
                    done += 1
                    if m:
                        cache[g] = m
                        if done % 10 == 0 or done == len(jobs):
                            dt = m["uw_thr"] - m["dw_thr"]
                            print(f"  [{done}/{len(jobs)}] gen {g}: spir all={m['spiral_all_pct']:.1f}% "
                                  f"p0={m['spiral_p0_pct']:.1f}% dw={m['spiral_dw_pct']:.1f}% "
                                  f"orb_p0={m['orbits_p0']:.2f} dThr={dt:+.2f}", flush=True)
                            save_cache(args.cache, cache)
        else:
            for j in jobs:
                g, m = _fetch_one_gen(j)
                done += 1
                if m:
                    cache[g] = m
                    dt = m["uw_thr"] - m["dw_thr"]
                    print(f"  [{done}/{len(jobs)}] gen {g}: spir all={m['spiral_all_pct']:.1f}% "
                          f"p0={m['spiral_p0_pct']:.1f}% dw={m['spiral_dw_pct']:.1f}% "
                          f"orb_p0={m['orbits_p0']:.2f} dThr={dt:+.2f}", flush=True)
                    save_cache(args.cache, cache)
        save_cache(args.cache, cache)

    records = [cache[g] for g in req_gens if g in cache]
    ref_label, ref_records = None, None
    if args.ref and ":" in args.ref:
        ref_label, ref_path = args.ref.split(":", 1)
        rc = load_cache(ref_path)
        if rc:
            ref_records = [rc[g] for g in sorted(rc)]

    plot_overshoot(records, ref_label, ref_records, args.label, args.total_gens, args.out)


if __name__ == "__main__":
    main()
