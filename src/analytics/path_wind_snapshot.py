#!/usr/bin/env python3
"""path_wind_snapshot.py — Latest-gen strategy snapshot by path × wind + tracking error.

Consolidates tracking_by_wind + score_by_path into one snapshot working on BOTH M1 and M2
(from the already-fetched latest-gen tick.csv + meta.yaml):

  Top row (3 panels):
    1. Tracking score/step & crash counts by realized wind bin (0-2, 2-4, 4-6, 6+ m/s)
    2. pctInStreak (%) by realized wind bin
    3. Path × wind score/step heatmap (6 paths × 4 wind bins)

  Bottom 2 rows (2x3 = 6 panels):
    Per-path ground-truth tracking-error distance histograms (m) with med, p90, %<5m.

Usage:
  path_wind_snapshot.py --csv tick.csv --meta meta.yaml --label NAME --gen N [--path3 randomA] -o out.png
"""
import argparse
import csv
import re
import sys
from collections import defaultdict

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

BINS = [(0, 2), (2, 4), (4, 6), (6, 99)]
BIN_LABELS = ["0–2", "2–4", "4–6", "6+"]
NPATH = 6
PATH_NAMES = ["StraightAndLevel", "SpiralClimb", "HorizFigure8", "slot3", "HighPerchSplitS", "SeededRandomB"]

SC_RE = re.compile(r"^\s+- idx:\s*(\d+)")
KV_RE = re.compile(r"^\s+([a-z_]+):\s*(.+?)\s*$")


def read_meta(path):
    out, cur, idx = {}, None, None
    with open(path, errors="replace") as f:
        for line in f:
            m = SC_RE.match(line)
            if m:
                if cur is not None:
                    out[idx] = cur
                idx, cur = int(m.group(1)), {}
                continue
            if cur is None:
                continue
            m = KV_RE.match(line)
            if not m:
                continue
            k, v = m.group(1), m.group(2)
            if k == "path_variant":
                cur["path"] = int(v)
            elif k == "score":
                cur["score"] = float(v)
            elif k == "crash_reason":
                cur["crashed"] = (v.strip() in {"Eval", "HullStrike", "Sim", "Boot"})
            elif k == "streak_steps":
                cur["streak_steps"] = float(v)
            elif k == "steps":
                sm = re.match(r"\s*(\d+)\s*/\s*(\d+)", v)
                if sm:
                    cur["steps"] = float(sm.group(1))
    if cur is not None:
        out[idx] = cur
    return out


def read_ticks(path):
    """Returns per-scenario wind speeds and per-scenario tracking-error distances (m)."""
    acc = defaultdict(lambda: {"wind": [], "err": []})
    with open(path) as f:
        r = csv.reader(f)
        h = next(r)
        ix = {n: i for i, n in enumerate(h)}
        for need in ("scenario", "wN", "wE"):
            if need not in ix:
                sys.exit(f"path_wind_snapshot: tick CSV lacks '{need}'")
        has_tr = all(c in ix for c in ("px", "py", "pz", "trX", "trY", "trZ"))
        has_dist = "dist" in ix
        if not has_tr and not has_dist:
            sys.exit("path_wind_snapshot: tick CSV lacks both trX/Y/Z and dist")

        iS, iWN, iWE = ix["scenario"], ix["wN"], ix["wE"]
        if has_tr:
            iPX, iPY, iPZ = ix["px"], ix["py"], ix["pz"]
            iTX, iTY, iTZ = ix["trX"], ix["trY"], ix["trZ"]
        else:
            iD = ix["dist"]

        for row in r:
            if len(row) < len(h):
                continue
            s = int(row[iS])
            d = acc[s]
            d["wind"].append((float(row[iWN]) ** 2 + float(row[iWE]) ** 2) ** 0.5)
            if has_tr:
                dx = float(row[iPX]) - float(row[iTX])
                dy = float(row[iPY]) - float(row[iTY])
                dz = float(row[iPZ]) - float(row[iTZ])
                d["err"].append((dx * dx + dy * dy + dz * dz) ** 0.5)
            else:
                d["err"].append(float(row[iD]))
    return acc


def bin_of(w):
    for i, (lo, hi) in enumerate(BINS):
        if lo <= w < hi:
            return i
    return len(BINS) - 1


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--csv", required=True)
    p.add_argument("--meta", required=True)
    p.add_argument("--label", default="run")
    p.add_argument("--gen", type=int, default=0)
    p.add_argument("--path3", default="slot3")
    p.add_argument("-o", "--out", required=True)
    a = p.parse_args()

    meta = read_meta(a.meta)
    ticks = read_ticks(a.csv)
    names = list(PATH_NAMES)
    names[3] = a.path3

    rows = []
    err_by_path = defaultdict(list)
    for idx, m in meta.items():
        t = ticks.get(idx)
        if not t or not t["wind"] or "score" not in m:
            continue
        pth = m.get("path", idx // 49)
        w = float(np.median(t["wind"]))
        rows.append(dict(
            idx=idx, path=pth, wind=w, bin=bin_of(w),
            score=-m["score"] / max(1.0, m.get("steps", 1.0)),
            streak_steps=m.get("streak_steps", 0.0),
            steps=m.get("steps", 0.0),
            crashed=bool(m.get("crashed")),
        ))
        err_by_path[pth].extend(t["err"])

    if not rows:
        sys.exit("path_wind_snapshot: no scenarios joined between meta and tick CSV")

    winds = np.array([r["wind"] for r in rows])
    spread = float(winds.max() - winds.min())
    nb = len(BINS)
    n = np.zeros(nb, int)
    score = np.full(nb, np.nan)
    crash = np.zeros(nb, int)
    instreak = np.full(nb, np.nan)
    for b in range(nb):
        rs = [r for r in rows if r["bin"] == b]
        n[b] = len(rs)
        if not rs:
            continue
        score[b] = float(np.mean([r["score"] for r in rs]))
        crash[b] = sum(r["crashed"] for r in rs)
        st = sum(r["steps"] for r in rs)
        instreak[b] = 100.0 * sum(r["streak_steps"] for r in rs) / st if st > 0 else np.nan

    heat = np.full((NPATH, nb), np.nan)
    heatn = np.zeros((NPATH, nb), int)
    for pth in range(NPATH):
        for b in range(nb):
            rs = [r for r in rows if r["path"] == pth and r["bin"] == b]
            heatn[pth, b] = len(rs)
            if rs:
                heat[pth, b] = float(np.mean([r["score"] for r in rs]))

    fig = plt.figure(figsize=(16.5, 11.5))
    gs_top = fig.add_gridspec(1, 3, left=0.055, right=0.945, top=0.92, bottom=0.56,
                              wspace=0.45, width_ratios=[1.0, 1.0, 1.35])
    gs_bot = fig.add_gridspec(2, 3, left=0.055, right=0.96, top=0.46, bottom=0.06,
                              wspace=0.22, hspace=0.35)

    x = np.arange(nb)

    # Top 1: tracking score/step + crashes by wind bin
    ax = fig.add_subplot(gs_top[0, 0])
    ax.bar(x, np.nan_to_num(score), color="tab:blue", alpha=0.85)
    for i in range(nb):
        yval = score[i] if not np.isnan(score[i]) else 0.0
        ax.text(i, yval, f"n={n[i]}\ncr {crash[i]}", ha="center", va="bottom", fontsize=8.5)
    top = float(np.nanmax(score)) if np.any(~np.isnan(score)) else 1.0
    ax.set_ylim(0, top * 1.28)
    ax.set_xticks(x)
    ax.set_xticklabels([f"{l} m/s" for l in BIN_LABELS])
    ax.set_ylabel("tracking score / step (↑ better)")
    ax.set_title("1. Score & crashes by realized wind", fontsize=10)
    ax.grid(True, axis="y", lw=0.4, alpha=0.4)

    # Top 2: pctInStreak by wind bin
    ax = fig.add_subplot(gs_top[0, 1])
    ax.bar(x, np.nan_to_num(instreak), color="tab:orange", alpha=0.85)
    for i in range(nb):
        if not np.isnan(instreak[i]):
            ax.text(i, instreak[i], f"{instreak[i]:.1f}%", ha="center", va="bottom", fontsize=8.5)
    top_s = float(np.nanmax(instreak)) if np.any(~np.isnan(instreak)) else 10.0
    ax.set_ylim(0, top_s * 1.18)
    ax.set_xticks(x)
    ax.set_xticklabels([f"{l} m/s" for l in BIN_LABELS])
    ax.set_ylabel("pctInStreak (%)")
    ax.set_title("2. Streak occupancy by wind bin", fontsize=10)
    ax.grid(True, axis="y", lw=0.4, alpha=0.4)

    # Top 3: path × wind heatmap
    ax = fig.add_subplot(gs_top[0, 2])
    im = ax.imshow(heat, aspect="auto", cmap="viridis", origin="upper")
    ax.set_xticks(x)
    ax.set_xticklabels(BIN_LABELS)
    ax.set_xlabel("wind bin (m/s)")
    ax.set_yticks(range(NPATH))
    ax.set_yticklabels([f"p{i} {names[i]}" for i in range(NPATH)], fontsize=8)
    hmax = float(np.nanmax(heat)) if np.any(~np.isnan(heat)) else 1.0
    for pth in range(NPATH):
        for b in range(nb):
            if heatn[pth, b]:
                ax.text(b, pth, f"{heat[pth, b]:.2f}\n(n{heatn[pth, b]})",
                        ha="center", va="center", fontsize=7.5,
                        color="white" if heat[pth, b] < 0.6 * hmax else "black")
    fig.colorbar(im, ax=ax, fraction=0.045, label="score / step")
    ax.set_title("3. Score heatmap: path × wind bin", fontsize=10)

    # Bottom 2x3: per-path tracking-error histograms
    all_err = np.concatenate([np.asarray(err_by_path[p], float) for p in range(NPATH) if err_by_path[p]])
    hi = float(np.percentile(all_err, 99)) if len(all_err) else 40.0
    hbins = np.linspace(0, max(10.0, hi), 40)
    pcolors = plt.cm.viridis(np.linspace(0.05, 0.85, NPATH))

    print(f"--- {a.label} gen {a.gen}: per-tick tracking error (m) by path ---")
    for pth in range(NPATH):
        ax = fig.add_subplot(gs_bot[pth // 3, pth % 3])
        e = np.asarray(err_by_path.get(pth, [0.0]), float)
        ax.hist(e, bins=hbins, color=pcolors[pth], alpha=0.85)
        med = float(np.median(e))
        p90 = float(np.percentile(e, 90))
        f5 = 100.0 * float((e < 5.0).mean())
        ax.axvline(med, color="k", ls="--", lw=1.3, label=f"med {med:.1f}m")
        ax.axvline(3.0, color="green", ls="-", lw=1.1, alpha=0.75, label="3m goal")
        ax.set_title(f"p{pth} {names[pth]}: med {med:.1f}m, p90 {p90:.1f}m, %<5m {f5:.0f}%", fontsize=9)
        ax.tick_params(labelsize=8)
        ax.grid(alpha=0.25)
        if pth // 3 == 1:
            ax.set_xlabel("tracking error (m)")
        if pth % 3 == 0:
            ax.set_ylabel("ticks")
        print(f"  p{pth} {names[pth]:<17}: med {med:5.1f}m  mean {e.mean():5.1f}m  p90 {p90:5.1f}m  %<5m {f5:4.1f}%")

    note = "" if spread > 1.0 else f"  [wind spread {spread:.2f} m/s — early ramp]"
    fig.suptitle(
        f"{a.label} — Path × Wind & Tracking Error Snapshot, gen {a.gen} "
        f"(wind {winds.min():.1f}–{winds.max():.1f} m/s, {len(rows)} scenarios; "
        f"overall med {np.median(all_err):.1f}m){note}",
        fontsize=11.5,
    )
    fig.savefig(a.out, dpi=110)
    print(f"wrote {a.out}  (bins n={[int(v) for v in n]}, spread {spread:.2f} m/s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
