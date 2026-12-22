#!/usr/bin/env python3
"""048 T027 (carried from 042 T068) — Unified Automated Receiver Regression Gate.

Runs:
  1. Dev CTest (`ctest --test-dir build -R beacon --output-on-failure`)
  2. Python unit/contract tests (`firmware/beacon-receiver/tests/python`)
  3. Full US1 slew, noise, saturation, CDMA & clutter benchmark comparing compiled C11
     `c11_048` against snapshotted `baseline_042` (`results/c11-slew-noise-bench.csv`)
  4. Optional `beaconpi5` `/data/pend4.bcnr` zero-regression gate (`--pi pi@10.42.0.153`)
"""

from __future__ import annotations

import argparse
from pathlib import Path
import subprocess
import sys

REPO_ROOT = Path(__file__).resolve().parents[3]


def run_step(label: str, cmd: list[str]) -> None:
    print(f"\n=== [regression] {label} ===")
    subprocess.check_call(cmd, cwd=str(REPO_ROOT))


def main() -> int:
    ap = argparse.ArgumentParser(description="048 unified beacon-receiver regression gate")
    ap.add_argument("--skip-sim", action="store_true", help="Skip full US1 slew/noise manifest")
    ap.add_argument("--skip-plots", action="store_true", help="Skip PNG chart generation")
    ap.add_argument("--pi", default=None, help="Run pend4 zero-regression on Pi host (e.g. pi@10.42.0.153)")
    args = ap.parse_args()

    run_step("1. Dev CTest (unit + NEON equivalence + golden parity)", [
        "ctest", "--test-dir", "build", "-R", "beacon", "--output-on-failure",
    ])

    run_step("2. Python US1/US3/US4 unit & contract tests", [
        "python3", "-m", "unittest", "discover", "-s", "firmware/beacon-receiver/tests/python", "-v",
    ])

    if not args.skip_sim:
        run_step("3. Compiled C11 c11_048 vs baseline_042 across full US1 slew/noise/clutter manifest", [
            "python3", "firmware/beacon-receiver/tools/sim_lab/bench_filters.py",
            "--manifest", "specs/048-fixed-camera-tracking/sim-manifest.json",
            "--filters", "baseline_042,c11_048",
            "--out-json", "specs/048-fixed-camera-tracking/results/c11-slew-noise-bench.json",
            "--out-csv", "specs/048-fixed-camera-tracking/results/c11-slew-noise-bench.csv",
        ])
        if not args.skip_plots:
            run_step("3b. Repeatable simulation PNG charts & event front-end diagnostics", [
                "python3", "firmware/beacon-receiver/tools/sim_lab/plot_bench.py",
                "--manifest", "specs/048-fixed-camera-tracking/sim-manifest.json",
                "--bench-json", "specs/048-fixed-camera-tracking/results/c11-slew-noise-bench.json",
                "--proto-json", "specs/048-fixed-camera-tracking/results/filter_bench.json",
                "--out-dir", "specs/048-fixed-camera-tracking/results/plots",
            ])

    if args.pi:
        run_step(f"4. Pi 5 CTest & pend4 zero-regression on {args.pi}", [
            "ssh", "-o", "ConnectTimeout=5", args.pi,
            "ctest --test-dir ~/autoc-beacon/build --output-on-failure && "
            "cd ~/autoc-beacon/firmware/beacon-receiver && "
            "~/autoc-beacon/build/firmware/beacon-receiver/beacon_trackd "
            "--config beacon-event.ini --source replay:/data/pend4.bcnr --emit json:- > /tmp/pend4_tracks.jsonl && "
            "python3 tools/pendulum_analyze.py --truth /data/pend4_truth.csv --track /tmp/pend4_tracks.jsonl --reacquire --rate",
        ])

    print("\n=== [regression] ALL GATES PASSED ===")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
