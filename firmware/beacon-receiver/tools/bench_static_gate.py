#!/usr/bin/env python3
"""048 T029 + T034 + static T037 — Live Automated Static-Bench Verification Suite.

Follows .agents/skills/beacon-bench/SKILL.md guardrails strictly:
  - Reads PSU status/meas before doing anything
  - Resolves emitter via ports.py (never hardcodes /dev/ttyACM*)
  - Verifies 38400 8N1 UART echo on every command
  - Always restores emitter 'R' in try...finally and verifies clean state on exit

Runs 3 live hardware gates against beaconpi5 (PiSP 640x400 -> 320x200 @ ~288 fps):
  A. T029: UART 'D' 31 <-> 'R' blank/unblank reacquisition (0.5 s, 2 s, 10 s),
           holdover expiry (>5 s on 5 s holdover config), and 'F' chip-rate skew
  B. T037 (static exposure-step): phase-immune photon attenuation sweep 200 -> 3 us
  C. T034: 60 s live continuous 320x200 NVMe recording with .meta.json + .thermal.csv
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import re
import subprocess
import sys
import threading
import time

import serial

REPO_ROOT = Path(__file__).resolve().parents[3]
PI_HOST = os.environ.get("PI", "pi@10.42.0.153")
AVR_PY = "/home/gmcnutt/.venvs/avr/bin/python"
RESULTS_DIR = REPO_ROOT / "specs/048-fixed-camera-tracking/results"

sys.path.insert(0, str(REPO_ROOT / "firmware/beacon-receiver/tools"))
from sidecar_io import read_versioned_csv, read_versioned_json, write_versioned_csv


def resolve_emitter_port() -> str:
    line = subprocess.check_output(
        [AVR_PY, str(REPO_ROOT / "firmware/beacon-decoder-stepfpga/host/ports.py"), "emitter"],
        text=True,
    ).strip()
    return line.split()[1]


def psu_check() -> tuple[str, str]:
    st = subprocess.check_output(
        [AVR_PY, str(REPO_ROOT / "firmware/beacon-decoder-stepfpga/host/psu.py"), "status"],
        text=True,
    ).strip()
    ms = subprocess.check_output(
        [AVR_PY, str(REPO_ROOT / "firmware/beacon-decoder-stepfpga/host/psu.py"), "meas"],
        text=True,
    ).strip()
    return st, ms


def send_uart(ser: serial.Serial, payload: bytes) -> bytes:
    ser.reset_input_buffer()
    ser.write(payload)
    ser.flush()
    echo = ser.read(len(payload))
    if echo != payload:
        raise RuntimeError(f"Emitter UART echo mismatch: sent {payload!r}, got {echo!r}")
    return echo


def run_uart_gating_gate(ser: serial.Serial) -> dict:
    """Gate A (T029): live UART 'D' 31 <-> 'R' blanking, holdover expiry, and 'F' skew."""
    print("\n=== Gate A (T029): Live UART 'D' 31 <-> 'R' + 'F' Skew on PiSP 320x200 ===")
    cmd = [
        "ssh", "-o", "ConnectTimeout=5", PI_HOST,
        "cd ~/autoc-beacon/firmware/beacon-receiver && "
        "~/autoc-beacon/build/firmware/beacon-receiver/beacon_trackd "
        "--config beacon-320x200.ini --source live --duration 42 --emit json:-",
    ]
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, bufsize=1)

    events: list[tuple[float, dict]] = []
    t_start = time.monotonic()

    def reader() -> None:
        assert proc.stdout is not None
        for line in proc.stdout:
            line = line.strip()
            if not line.startswith("{"):
                continue
            try:
                rec = json.loads(line)
                events.append((time.monotonic() - t_start, rec))
            except json.JSONDecodeError:
                pass

    th = threading.Thread(target=reader, daemon=True)
    th.start()

    def wait_until(target_s: float) -> None:
        rem = target_s - (time.monotonic() - t_start)
        if rem > 0:
            time.sleep(rem)

    # Timeline (all relative to t_start):
    #  0..4s  : nominal 'R' initial lock
    #  4..4.5s: blank 0.5 s ('D' 31 -> 'R')
    #  7..9s  : blank 2.0 s ('D' 31 -> 'R')
    # 12..22s : blank 10.0 s ('D' 31 -> 'R') — holdover reacq test
    # 26..38s : 'F' 133 (+0.48% ≈ +0.58 Hz skew) — GlobalClock rate tracking
    # 38..42s : restore 'R'
    schedule: list[tuple[float, str, bytes]] = [
        (0.2,  "init_R",     b"R"),
        (4.0,  "blank_0.5s", bytes([ord("D"), 31])),
        (4.5,  "unblank_0.5s", b"R"),
        (7.0,  "blank_2.0s", bytes([ord("D"), 31])),
        (9.0,  "unblank_2.0s", b"R"),
        (12.0, "blank_10s",  bytes([ord("D"), 31])),
        (22.0, "unblank_10s", b"R"),
        (26.0, "skew_F133",  bytes([ord("F"), 133])),
        (38.0, "restore_R",  b"R"),
    ]
    marks: dict[str, float] = {}
    for ts, label, payload in schedule:
        wait_until(ts)
        send_uart(ser, payload)
        marks[label] = time.monotonic() - t_start
        print(f"  t={marks[label]:5.2f}s  sent {label:14s} ({payload!r}) — echo OK")

    stderr_txt = proc.stderr.read() if proc.stderr else ""
    proc.wait(timeout=15)
    th.join(timeout=5)

    def has_code_b_lock(rec: dict) -> bool:
        for tr in rec.get("tracks", []):
            if tr.get("code") == "B" and (int(tr.get("flags", 0)) & 0x02) != 0 and float(tr.get("q", 0)) >= 0.70:
                return True
        return False

    def first_lock_after(t_mark: float, t_limit: float) -> float | None:
        for t, rec in events:
            if t_mark + 0.05 <= t <= t_limit and has_code_b_lock(rec):
                return (t - t_mark) * 1000.0
        return None

    def first_drop_after(t_mark: float, t_limit: float) -> float | None:
        for t, rec in events:
            if t_mark <= t <= t_limit and not has_code_b_lock(rec):
                return (t - t_mark) * 1000.0
        return None

    # Measure rate tracking during 'F' 133 (t=26..38s)
    hz_before = [float(tr["chip_hz"]) for t, r in events if 2.0 <= t <= 3.8 for tr in r.get("tracks", []) if tr.get("code") == "B"]
    hz_skew = [float(tr["chip_hz"]) for t, r in events if 33.0 <= t <= 37.8 for tr in r.get("tracks", []) if tr.get("code") == "B"]
    q_skew = [float(tr["q"]) for t, r in events if 28.0 <= t <= 37.8 for tr in r.get("tracks", []) if tr.get("code") == "B"]

    # Holdover expiry test on a temporary 3 s holdover ini (5 s blank -> must expire & cold-reacq)
    print("  Running 3 s holdover expiry -> cold reacquisition check...")
    cmd_ho = [
        "ssh", "-o", "ConnectTimeout=5", PI_HOST,
        "cd ~/autoc-beacon/firmware/beacon-receiver && "
        "sed 's/clock_holdover_ms = 60000/clock_holdover_ms = 3000/' beacon-320x200.ini > /tmp/ho3s.ini && "
        "~/autoc-beacon/build/firmware/beacon-receiver/beacon_trackd "
        "--config /tmp/ho3s.ini --source live --duration 12 --emit json:-",
    ]
    p2 = subprocess.Popen(cmd_ho, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, bufsize=1)
    ev2: list[tuple[float, dict]] = []
    t2 = time.monotonic()

    def r2() -> None:
        assert p2.stdout is not None
        for line in p2.stdout:
            if line.startswith("{"):
                try:
                    ev2.append((time.monotonic() - t2, json.loads(line)))
                except json.JSONDecodeError:
                    pass

    th2 = threading.Thread(target=r2, daemon=True)
    th2.start()
    time.sleep(2.5)
    send_uart(ser, bytes([ord("D"), 31]))
    time.sleep(5.0)  # exceeds 3.0 s clock_holdover_ms -> expires to UNSYNCED
    send_uart(ser, b"R")
    t_unblank_ho = time.monotonic() - t2
    p2.wait(timeout=15)
    th2.join(timeout=5)
    cold_reacq_ms = None
    for t, rec in ev2:
        if t >= t_unblank_ho + 0.05 and has_code_b_lock(rec):
            cold_reacq_ms = (t - t_unblank_ho) * 1000.0
            break

    m_dead = re.search(r"deadline margin.*?misses (\d+)/(\d+)", stderr_txt)
    res = {
        "n_records": len(events),
        "drop_detect_0.5s_ms": first_drop_after(marks["blank_0.5s"], marks["unblank_0.5s"] + 1.0),
        "reacq_after_0.5s_ms": first_lock_after(marks["unblank_0.5s"], marks["blank_2.0s"]),
        "drop_detect_2.0s_ms": first_drop_after(marks["blank_2.0s"], marks["unblank_2.0s"]),
        "reacq_after_2.0s_ms": first_lock_after(marks["unblank_2.0s"], marks["blank_10s"]),
        "reacq_after_10s_holdover_ms": first_lock_after(marks["unblank_10s"], marks["skew_F133"]),
        "reacq_after_holdover_expiry_cold_ms": cold_reacq_ms,
        "hz_nominal_mean": sum(hz_before) / len(hz_before) if hz_before else 0.0,
        "hz_skew_F133_mean": sum(hz_skew) / len(hz_skew) if hz_skew else 0.0,
        "q_skew_F133_mean": sum(q_skew) / len(q_skew) if q_skew else 0.0,
        "skew_lock_ticks": len(q_skew),
        "deadline_misses": int(m_dead.group(1)) if m_dead else -1,
        "deadline_total": int(m_dead.group(2)) if m_dead else -1,
    }
    print("  Gate A summary:", json.dumps(res, indent=2))
    return res


def run_exposure_sweep_gate(ser: serial.Serial) -> list[dict]:
    """Gate B (static T037): phase-immune photon attenuation via OV9281 manual exposure_us."""
    print("\n=== Gate B (static T037): Exposure-Step Saturation & Weak-SNR Sweep (200 -> 3 us) ===")
    send_uart(ser, b"R")
    rows: list[dict] = []
    exposures = [200, 150, 100, 53, 25, 12, 6, 3]
    for exp_us in exposures:
        cmd = [
            "ssh", "-o", "ConnectTimeout=5", PI_HOST,
            f"cd ~/autoc-beacon/firmware/beacon-receiver && "
            f"sed -e 's/exposure_min_us = 150/exposure_min_us = {exp_us}/' "
            f"-e 's/exposure_max_us = 150/exposure_max_us = {exp_us}/' "
            f"beacon-320x200.ini > /tmp/exp_{exp_us}.ini && "
            f"~/autoc-beacon/build/firmware/beacon-receiver/beacon_trackd "
            f"--config /tmp/exp_{exp_us}.ini --source live --duration 3 --emit json:-",
        ]
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=20)
        recs = [json.loads(l) for l in p.stdout.splitlines() if l.startswith("{")]
        # Skip initial 0.5 s (10 ticks) acquisition settle
        steady = recs[10:] if len(recs) > 10 else recs
        locks = 0
        qs: list[float] = []
        lhs: list[float] = []
        sats = 0
        for r in steady:
            for tr in r.get("tracks", []):
                if tr.get("code") == "B" and (int(tr.get("flags", 0)) & 0x02):
                    locks += 1
                    qs.append(float(tr.get("q", 0)))
                    lhs.append(float(tr.get("lh", 0)))
                    if int(tr.get("flags", 0)) & 0x08:
                        sats += 1
                    break
        m_dead = re.search(r"deadline margin.*?misses (\d+)/(\d+)", p.stderr)
        duty = locks / max(1, len(steady))
        row = {
            "exposure_us": exp_us,
            "atten_factor_vs_150us": round(150.0 / exp_us, 2),
            "equiv_range_mult_vs_150us": round((150.0 / exp_us) ** 0.5, 2),
            "steady_ticks": len(steady),
            "lock_ticks": locks,
            "lock_duty": round(duty, 3),
            "q_mean": round(sum(qs) / len(qs), 3) if qs else 0.0,
            "lh_mean": round(sum(lhs) / len(lhs), 3) if lhs else 0.0,
            "sat_ticks": sats,
            "deadline_misses": int(m_dead.group(1)) if m_dead else -1,
        }
        rows.append(row)
        print(
            f"  exp={exp_us:3d}us (x{row['atten_factor_vs_150us']:5.1f} atten / {row['equiv_range_mult_vs_150us']:4.2f}x range): "
            f"duty={100*duty:5.1f}%  q={row['q_mean']:.3f}  lh={row['lh_mean']:.3f}  sat={sats}/{len(steady)}  misses={row['deadline_misses']}"
        )
    return rows


def run_thermal_soak_gate(ser: serial.Serial) -> dict:
    """Gate C (T034): 60 s continuous 320x200 NVMe recording with .meta.json + .thermal.csv."""
    print("\n=== Gate C (T034): 60 s Live Continuous 320x200 NVMe Recording + Sidecar/Thermal Soak ===")
    send_uart(ser, b"R")
    cmd = [
        "ssh", "-o", "ConnectTimeout=5", PI_HOST,
        "cd ~/autoc-beacon/firmware/beacon-receiver && "
        "rm -f /data/bench_048_soak.bcnr /data/bench_048_soak.meta.json /data/bench_048_soak.thermal.csv && "
        "~/autoc-beacon/build/firmware/beacon-receiver/beacon_trackd "
        "--config beacon-320x200.ini --source live --duration 60 "
        "--record /data/bench_048_soak.bcnr --record-mode continuous "
        "--tripod 37.386100,-122.083900,32.00,180.00,35.00 --emit json:- > /dev/null && "
        "~/autoc-beacon/build/firmware/beacon-receiver/bcnr_info /data/bench_048_soak.bcnr",
    ]
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=120)
    print(p.stderr.strip())
    print(p.stdout.strip())
    if p.returncode != 0:
        raise RuntimeError(f"Thermal soak failed with rc={p.returncode}")

    meta_txt = subprocess.check_output(
        ["ssh", PI_HOST, "cat /data/bench_048_soak.meta.json"], text=True
    )
    therm_txt = subprocess.check_output(
        ["ssh", PI_HOST, "cat /data/bench_048_soak.thermal.csv"], text=True
    )
    # Clean up the ~1.1 GB temp .bcnr on Pi NVMe after verification
    subprocess.check_call(
        ["ssh", PI_HOST, "rm -f /data/bench_048_soak.bcnr /data/bench_048_soak.meta.json /data/bench_048_soak.thermal.csv /tmp/ho3s.ini /tmp/exp_*.ini"]
    )

    meta_out = RESULTS_DIR / "bench-soak.meta.json"
    therm_out = RESULTS_DIR / "bench-thermal.csv"
    meta_out.write_text(meta_txt)
    therm_out.write_text(therm_txt)

    meta = read_versioned_json(meta_out, expected_version=1)
    _, trows = read_versioned_csv(therm_out, expected_version=1)
    soc_temps = [float(r["soc_temp_c"]) for r in trows]
    nvme_temps = [float(r["nvme_temp_c"]) for r in trows if float(r["nvme_temp_c"]) > 0]
    thr_set = sorted({r["throttled_hex"] for r in trows})
    m_rec = re.search(r"recorder (\d+) offered, (\d+) written, (\d+) DROPPED", p.stderr)
    m_dead = re.search(r"deadline margin min/p1/median ([\d-]+)/([\d-]+)/([\d-]+) us, misses (\d+)/(\d+)", p.stderr)

    return {
        "meta_format_version": meta["format_version"],
        "sensor_mode": meta["sensor_mode"],
        "output_mode": meta["output_mode"],
        "ntp_synced": meta["ntp_synced"],
        "thermal_rows": len(trows),
        "soc_temp_min_c": min(soc_temps) if soc_temps else -1,
        "soc_temp_max_c": max(soc_temps) if soc_temps else -1,
        "nvme_temp_max_c": max(nvme_temps) if nvme_temps else -1,
        "throttled_hex_values": thr_set,
        "frames_offered": int(m_rec.group(1)) if m_rec else -1,
        "frames_written": int(m_rec.group(2)) if m_rec else -1,
        "frames_dropped": int(m_rec.group(3)) if m_rec else -1,
        "deadline_min_us": int(m_dead.group(1)) if m_dead else -1,
        "deadline_p1_us": int(m_dead.group(2)) if m_dead else -1,
        "deadline_med_us": int(m_dead.group(3)) if m_dead else -1,
        "deadline_misses": int(m_dead.group(4)) if m_dead else -1,
        "deadline_total": int(m_dead.group(5)) if m_dead else -1,
    }


def main() -> int:
    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    psu_st, psu_ms = psu_check()
    print(f"Pre-flight PSU: {psu_st} | {psu_ms}")
    port = resolve_emitter_port()
    print(f"Pre-flight emitter: {port}")

    with serial.Serial(port, 38400, timeout=0.5) as ser:
        try:
            send_uart(ser, b"R")
            gate_a = run_uart_gating_gate(ser)
            gate_b = run_exposure_sweep_gate(ser)
            gate_c = run_thermal_soak_gate(ser)
        finally:
            send_uart(ser, b"R")
            print("\nCleanup: restored emitter 'R' (echo verified).")

    # Save structured CSV for exposure sweep
    write_versioned_csv(
        RESULTS_DIR / "bench-weak-snr.csv",
        list(gate_b[0].keys()),
        gate_b,
        format_version=1,
    )

    # Save concise markdown report
    md = [
        "# 048 Static-Bench Gate Report (`T029`, `T034`, static `T037`)",
        "",
        f"- **PSU pre-flight:** `{psu_st}` / `{psu_ms}`",
        f"- **Emitter UART:** `{port}` (`38400 8N1`, echo verified on every command, restored to `'R'`)",
        f"- **Receiver:** `{PI_HOST}` running PiSP `640x400 -> 320x200 @ ~288 fps` (`beacon-320x200.ini`)",
        "",
        "## Gate A (`T029`) — Live UART `'D' 31` ↔ `'R'` Gating, Holdover & `'F'` Rate Skew",
        "",
        "| Metric | Measured |",
        "|---|---|",
        f"| Drop detect latency (`0.5 s` blank) | `{gate_a['drop_detect_0.5s_ms']}` ms |",
        f"| Warm reacquisition after `0.5 s` blank | `{gate_a['reacq_after_0.5s_ms']}` ms |",
        f"| Warm reacquisition after `2.0 s` blank | `{gate_a['reacq_after_2.0s_ms']}` ms |",
        f"| Holdover reacquisition after `10.0 s` blank | `{gate_a['reacq_after_10s_holdover_ms']}` ms |",
        f"| Cold reacquisition after holdover expiry (`>3 s` on 3 s config) | `{gate_a['reacq_after_holdover_expiry_cold_ms']}` ms |",
        f"| Nominal tracked `chip_hz` | `{gate_a['hz_nominal_mean']:.2f}` Hz |",
        f"| Skewed `'F' 133` (`+0.58 Hz`) tracked `chip_hz` / `q` | `{gate_a['hz_skew_F133_mean']:.2f}` Hz / `q={gate_a['q_skew_F133_mean']:.3f}` (`{gate_a['skew_lock_ticks']}` ticks) |",
        f"| Live deadline misses | `{gate_a['deadline_misses']}/{gate_a['deadline_total']}` |",
        "",
        "## Gate B (static `T037`) — Phase-Immune Exposure-Step Weak-SNR & Saturation Sweep",
        "",
        "| `exposure_us` | Atten vs 150 µs | Equiv Range Mult | Lock Duty | Mean `q` | Mean `lh` | Sat Ticks | Deadline Misses |",
        "|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for r in gate_b:
        md.append(
            f"| {r['exposure_us']} | {r['atten_factor_vs_150us']}× | {r['equiv_range_mult_vs_150us']}× | "
            f"{100*r['lock_duty']:.1f}% | {r['q_mean']:.3f} | {r['lh_mean']:.3f} | "
            f"{r['sat_ticks']}/{r['steady_ticks']} | {r['deadline_misses']} |"
        )
    md.extend([
        "",
        "## Gate C (`T034`) — 60 s Continuous PiSP `320×200` NVMe Recording + Sidecar/Thermal Soak",
        "",
        f"- **Sidecar `.meta.json`:** `format_version={gate_c['meta_format_version']}`, `sensor_mode={gate_c['sensor_mode']}`, `output_mode={gate_c['output_mode']}`, `ntp_synced={gate_c['ntp_synced']}`",
        f"- **Recorder:** `{gate_c['frames_written']}/{gate_c['frames_offered']}` written, **`{gate_c['frames_dropped']}` DROPPED**",
        f"- **Live deadline margin:** min/p1/med = `{gate_c['deadline_min_us']}/{gate_c['deadline_p1_us']}/{gate_c['deadline_med_us']} µs`, misses = **`{gate_c['deadline_misses']}/{gate_c['deadline_total']}`**",
        f"- **Thermal sidecar (`bench-thermal.csv`):** `{gate_c['thermal_rows']}` rows (1 Hz), SoC `{gate_c['soc_temp_min_c']:.1f}–{gate_c['soc_temp_max_c']:.1f}°C`, NVMe max `{gate_c['nvme_temp_max_c']:.1f}°C`, `throttled_hex = {gate_c['throttled_hex_values']}`",
        "",
    ])
    (RESULTS_DIR / "bench-static-gate.md").write_text("\n".join(md))
    print(f"\nWrote {RESULTS_DIR / 'bench-static-gate.md'}, bench-weak-snr.csv, bench-thermal.csv")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
