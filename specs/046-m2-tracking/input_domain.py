#!/usr/bin/env python3
"""046 FR-008 — M2 70-input domain, dead-band & scaling audit.

Reads a tracker-mode per-tick CSV from `dmp-dump --csv-only` and prints
per-slot statistics (min, p05, mean, p95, max, std, saturation %, sentinel/zero %)
across all 70 Layout v5 M2 input slots, derived dynamically from
`include/autoc/nn/nn_inputs.h` (`kTrackerInputMeta`).

Flags any slot that is:
  - DEAD/NEAR-CONSTANT (std < 0.02)
  - HOT/UNSCALED (p95(|x|) > 3.0)
  - SATURATED (|x| > 0.99 on > 80% of ticks for bounded channels)

Usage:
  python3 specs/046-m2-tracking/input_domain.py <tick.csv> [--json out.json]
"""

import argparse
import csv
import json
import os
import re
import sys
import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))


def parse_tracker_meta():
    path = os.path.join(REPO, "include", "autoc", "nn", "nn_inputs.h")
    txt = open(path).read()
    mac = re.search(r"#define\s+CRAFT_COMMON_INPUT_META\s+(.*?)(?=\n\n)", txt, re.S)
    macro_body = mac.group(1).replace("\\\n", " ") if mac else ""
    m = re.search(r"kTrackerInputMeta\[\]\s*=\s*\{(.*?)\n\};", txt, re.S)
    if not m:
        raise RuntimeError("Could not parse kTrackerInputMeta from nn_inputs.h")
    body = m.group(1).replace("CRAFT_COMMON_INPUT_META", macro_body)
    return re.findall(r'\{\s*"([A-Z0-9_]+)"\s*,\s*"([^"]+)"', body)


def main():
    ap = argparse.ArgumentParser(description="M2 input-domain / scaling audit (FR-008)")
    ap.add_argument("tick_csv", help="Tracker dmp-dump --csv-only output file")
    ap.add_argument("--json", dest="json_out", help="Optional JSON summary output")
    args = ap.parse_args()

    meta = parse_tracker_meta()
    cols = {short: [] for _, short in meta}
    with open(args.tick_csv) as fh:
        reader = csv.DictReader(fh)
        missing = [short for _, short in meta if short not in (reader.fieldnames or [])]
        if missing:
            print(f"ERROR: tick CSV missing {len(missing)} tracker slot(s): {missing[:10]}",
                  file=sys.stderr)
            return 1
        n_rows = 0
        for row in reader:
            n_rows += 1
            for _, short in meta:
                cols[short].append(float(row[short]))

    if n_rows == 0:
        print("ERROR: tick CSV has 0 rows", file=sys.stderr)
        return 1

    print(f"M2 Input Domain Audit (Layout v5, {len(meta)} slots, {n_rows} ticks)")
    print(f"{'Idx':>3}  {'Slot':<24} {'Col':<7} {'min':>7} {'p05':>7} {'mean':>7} "
          f"{'p95':>7} {'max':>7} {'std':>7} {'p95|x|':>7} {'zero%':>6} {'flags'}")
    print("-" * 116)

    records = []
    flagged = []
    for idx, (name, short) in enumerate(meta):
        arr = np.asarray(cols[short], dtype=np.float64)
        vmin = float(arr.min())
        vmax = float(arr.max())
        mean = float(arr.mean())
        std = float(arr.std())
        p05 = float(np.percentile(arr, 5))
        p95 = float(np.percentile(arr, 95))
        p95_abs = float(np.percentile(np.abs(arr), 95))
        zero_pct = float((arr == 0.0).mean() * 100.0)
        sent_pct = float((arr >= 1.25).mean() * 100.0) if "CEP" in name else 0.0

        flags = []
        if std < 0.02:
            flags.append("LOW_STD")
        if p95_abs > 3.0:
            flags.append("HOT_SCALE")
        if "CEP" in name and sent_pct > 50.0:
            flags.append(f"SENT={sent_pct:.0f}%")
        if name == "DIST_TO_BOUNDARY" and float((arr > 0.99).mean() * 100.0) > 80.0:
            flags.append("SAT>0.99")

        flag_str = ",".join(flags)
        if flags:
            flagged.append((idx, name, flag_str))
        print(f"{idx:3d}  {name:<24} {short:<7} {vmin:7.3f} {p05:7.3f} {mean:7.3f} "
              f"{p95:7.3f} {vmax:7.3f} {std:7.3f} {p95_abs:7.3f} {zero_pct:5.1f}% {flag_str}")
        records.append({
            "idx": idx, "name": name, "col": short,
            "min": vmin, "p05": p05, "mean": mean, "p95": p95, "max": vmax,
            "std": std, "p95_abs": p95_abs, "zero_pct": zero_pct,
            "flags": flags,
        })

    print("-" * 116)
    print(f"Summary: {len(meta)} slots audited, {len(flagged)} flagged:")
    for idx, name, fl in flagged:
        print(f"  [{idx:2d}] {name}: {fl}")

    if args.json_out:
        with open(args.json_out, "w") as fh:
            json.dump({"n_ticks": n_rows, "slots": records}, fh, indent=2)
    return 0


if __name__ == "__main__":
    sys.exit(main())
