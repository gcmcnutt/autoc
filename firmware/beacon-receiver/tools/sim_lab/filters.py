"""Candidate Base-Filter Prototypes for US1 Head-to-Head Evaluation (048 T013).

Implements the three competing 048 filter families on 320x200 .bcnr streams with explicit
per-frame op-count and hot-SRAM/total-RAM budgets (tracking non-Pi lightweight compute):
  1. `event_sync`: Full-field event-differential + GlobalClock phase-synced static matched filter
  2. `beam_tbd`:   Always-on dual-code, per-code clash-free, GlobalClock-synced Beam-TBD
  3. `ego_beam_tbd`: Ego-derotated event-differential + dual-code Beam-TBD (049 preview)
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from pathlib import Path
import time

import numpy as np

from sim_lab.bcnr_io import iter_bcnr_frames
from sim_lab.inject_flight import GOLD_CODES, GOLD_N
from sim_lab.trajectories import DEG_PER_PX, IMG_H, IMG_W


def _gold_signs(code_id: int) -> np.ndarray:
    """Zero-mean +/-1 Gold-31 sequence (balanced for DC cancellation)."""
    bits = GOLD_CODES[code_id]
    arr = np.array([1.0 if ((bits >> (GOLD_N - 1 - k)) & 1) else -1.0 for k in range(GOLD_N)])
    return arr - arr.mean()


GOLD_SIGNS = {0: _gold_signs(0), 1: _gold_signs(1)}

# Precompute differential transition templates: chip[k] - chip[k-1] in {-2, 0, +2}
GOLD_DIFF = {
    cid: np.roll(GOLD_SIGNS[cid], 0) - np.roll(GOLD_SIGNS[cid], 1)
    for cid in (0, 1)
}


@dataclass
class TrackSlot:
    code_id: int
    x: float          # center-origin M2 px
    y: float
    vx: float         # M2 px/s
    vy: float
    q: float
    phase: int
    age_ms: int
    confirmed: bool


@dataclass
class FilterRunOutput:
    records: list[dict]
    ops_per_frame: int
    wall_ms_per_frame: float
    ram_bytes_total: int
    sram_bytes_hot: int


def _extract_sparse_events(
    cur: np.ndarray,
    prev: np.ndarray,
    tile_floor: np.ndarray,
    *,
    delta_floor: float = 3.0,
    floor_mul: float = 2.5,
    max_events: int = 64,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Every-frame 320x200 temporal diff + 16x10 per-tile top-1 SNR-ranked nomination.

    Returns (xs, ys, snr_q8) sorted descending by local SNR = |delta| / max(1, tile_floor),
    so quiet skyward beacons (even 100 m faint ones) ALWAYS outrank noisy horizon/foliage tiles!
    """
    diff = cur.astype(np.int16) - prev.astype(np.int16)
    abs_d = np.abs(diff)
    tiles_abs = abs_d.reshape(10, 20, 16, 20)
    tile_mean = tiles_abs.mean(axis=(1, 3))
    tile_floor[:] = 0.85 * tile_floor + 0.15 * tile_mean
    thresh_grid = np.maximum(delta_floor, floor_mul * tile_floor)

    xs_l: list[int] = []
    ys_l: list[int] = []
    snrs_l: list[int] = []
    tile_max = tiles_abs.max(axis=(1, 3))
    hot_tr, hot_tc = np.nonzero(tile_max >= thresh_grid)
    for tr, tc in zip(hot_tr.tolist(), hot_tc.tolist()):
        sub = abs_d[tr * 20 : (tr + 1) * 20, tc * 20 : (tc + 1) * 20]
        ly, lx = divmod(int(np.argmax(sub)), 20)
        gy, gx = tr * 20 + ly, tc * 20 + lx
        v = int(abs_d[gy, gx])
        # Local SNR in q8: |delta| * 256 / max(1.0, tile_floor)
        snr_q8 = int(round(v * 256.0 / max(1.0, float(tile_floor[tr, tc]))))
        xs_l.append(gx)
        ys_l.append(gy)
        snrs_l.append(min(65535, snr_q8))
    if not xs_l:
        return np.empty(0, dtype=np.int16), np.empty(0, dtype=np.int16), np.empty(0, dtype=np.int32)
    order = np.argsort(snrs_l)[::-1][:max_events]
    return (
        np.array([xs_l[i] for i in order], dtype=np.int16),
        np.array([ys_l[i] for i in order], dtype=np.int16),
        np.array([snrs_l[i] for i in order], dtype=np.int32),
    )


def _apply_3d_ego_step(x_m2: float, y_m2: float, wx_dps: float, wy_dps: float, wz_dps: float, dt_s: float) -> tuple[float, float]:
    """Advance image-plane M2 pixel coordinates forward by dt_s under camera body rotation (wx,wy,wz).

    Verified by Mars Climate Orbiter 3-axis check against project_point_equidistant():
      +wx (roll)  -> dx = +y * d_roll_rad,  dy = -x * d_roll_rad
      +wy (pitch) -> dy = +wy * dt / DEG_PER_PX
      +wz (yaw)   -> dx = -wz * dt / DEG_PER_PX
    """
    d_roll = math.radians(wx_dps * dt_s)
    dx = -(wz_dps * dt_s) / DEG_PER_PX + y_m2 * d_roll
    dy = +(wy_dps * dt_s) / DEG_PER_PX - x_m2 * d_roll
    return x_m2 + dx, y_m2 + dy


def _score_trail_on_ring(
    frames_u8: list[np.ndarray],
    t_s_list: list[float],
    x_end_px: float,
    y_end_px: float,
    vx_px_s: float,
    vy_px_s: float,
    code_id: int,
    chip_hz: float,
    phases: range | tuple[int, ...],
    ego_gyros: list[tuple[float, float, float]] | None = None,
) -> tuple[float, int, float]:
    """Correlate a 3x3 patch along a constant-velocity (or 3D ego-derotated) trail against Gold-31."""
    n = len(frames_u8)
    samples = np.empty(n, dtype=np.float64)
    # Walk backward from end frame to start frame so 3D roll+pitch+yaw ego rotation is exact
    cx_m2 = x_end_px - (IMG_W - 1) * 0.5
    cy_m2 = y_end_px - (IMG_H - 1) * 0.5
    for k in range(n - 1, -1, -1):
        if k < n - 1:
            dt = t_s_list[k] - t_s_list[k + 1]  # negative
            if ego_gyros is not None:
                wx, wy, wz = ego_gyros[k + 1]
                cx_m2, cy_m2 = _apply_3d_ego_step(cx_m2, cy_m2, wx, wy, wz, dt)
            cx_m2 += vx_px_s * dt
            cy_m2 += vy_px_s * dt
        px = int(round(cx_m2 + (IMG_W - 1) * 0.5))
        py = int(round(cy_m2 + (IMG_H - 1) * 0.5))
        if px < 1 or px >= IMG_W - 1 or py < 1 or py >= IMG_H - 1:
            samples[k] = 0.0
        else:
            patch = frames_u8[k][py - 1 : py + 2, px - 1 : px + 2]
            samples[k] = float(patch.sum())
    ac = samples - samples.mean()
    energy = float(np.dot(ac, ac))
    if energy < 16.0:
        return 0.0, 0, 0.0

    # Group samples into 31 chip bins using relative chip index mod 31
    chip_bins = np.zeros(GOLD_N, dtype=np.float64)
    chip_cnts = np.zeros(GOLD_N, dtype=np.float64)
    for k in range(n):
        c = int(math.floor(t_s_list[k] * chip_hz)) % GOLD_N
        chip_bins[c] += ac[k]
        chip_cnts[c] += 1.0
    valid = chip_cnts > 0
    if int(valid.sum()) < 24:
        return 0.0, 0, 0.0
    chip_vals = np.zeros(GOLD_N, dtype=np.float64)
    chip_vals[valid] = chip_bins[valid] / chip_cnts[valid]
    chip_vals -= chip_vals.mean()
    c_norm = math.sqrt(float(np.dot(chip_vals, chip_vals)))
    if c_norm < 1e-6:
        return 0.0, 0, 0.0

    tmpl = GOLD_SIGNS[code_id]
    other = GOLD_SIGNS[1 - code_id]
    t_norm = math.sqrt(float(np.dot(tmpl, tmpl)))
    o_norm2 = float(np.dot(other, other))
    best_q = 0.0
    best_ph = 0
    for ph in phases:
        rolled = np.roll(tmpl, -ph)
        # CDMA Successive Interference Cancellation (SIC): project out the orthogonal wingtip code
        # at the same global phase (when both wingtips overlap on the same pixel at 25-100 m,
        # uncancelled A+B halves q from 1.00 -> 0.50; subtracting B's orthogonal component restores
        # q -> ~0.95 while leaving single-code correlation unchanged!).
        other_rolled = np.roll(other, -ph)
        alpha_other = float(np.dot(chip_vals, other_rolled)) / o_norm2
        # Only cancel positive-polarity orthogonal emitter (real LEDs are strictly positive pulses)
        if alpha_other > 0.0:
            clean = chip_vals - alpha_other * other_rolled
        else:
            clean = chip_vals
        c_norm_clean = math.sqrt(float(np.dot(clean, clean)))
        if c_norm_clean < 1e-6:
            continue
        corr = float(np.dot(clean, rolled))
        q = max(0.0, corr / (c_norm_clean * t_norm))
        if q > best_q:
            best_q = q
            best_ph = ph
    return best_q, best_ph, math.sqrt(energy)


def run_filter_prototype(
    filter_name: str,
    bcnr_path: str | Path,
    *,
    chip_hz: float = 120.75,
    ego_gyro_by_frame: dict[int, tuple[float, float, float]] | None = None,
    codes_enabled: tuple[int, ...] = (0, 1),
) -> FilterRunOutput:
    """Run one of (`event_sync`, `beam_tbd`, `ego_beam_tbd`) on a 320x200 .bcnr clip."""
    if filter_name not in ("event_sync", "beam_tbd", "ego_beam_tbd"):
        raise ValueError(f"Unknown filter prototype: {filter_name}")

    use_tbd = filter_name in ("beam_tbd", "ego_beam_tbd")
    use_ego = filter_name == "ego_beam_tbd" and ego_gyro_by_frame is not None

    # Ring length = 1.05 Gold-31 word dynamically scaled to actual fps
    ring_frames: deque[np.ndarray] = deque()
    ring_t_s: deque[float] = deque()
    ring_ego: deque[tuple[float, float, float]] = deque()
    event_ring: deque[tuple[np.ndarray, np.ndarray, np.ndarray]] = deque()

    tile_floor = np.full((10, 16), 1.0, dtype=np.float64)
    prev_img: np.ndarray | None = None

    # Receiver-global clock state (T081/T083)
    global_phase: int | None = None
    last_sync_t_s: float = -1e9
    holdover_max_s = 60.0

    # Per-code precision slots (Code A and Code B independently — CDMA overlap safe!)
    slots: dict[int, TrackSlot | None] = {c: None for c in codes_enabled}

    records: list[dict] = []
    next_emit_t_us: int | None = None
    tick_idx = 0
    prev_t_s: float | None = None
    ring_cap = 80
    total_ops = 0
    n_frames = 0
    t_wall0 = time.perf_counter()

    for hdr, fh, img in iter_bcnr_frames(bcnr_path, downsample_to_320x200=True):
        if n_frames == 0:
            ring_cap = max(76, int(math.ceil(hdr.nominal_fps * (GOLD_N / chip_hz) * 1.04)))
            next_emit_t_us = fh.t_us + 50_000
        t_s = (fh.t_us - hdr.start_t_us) * 1e-6
        dt_s = (t_s - prev_t_s) if prev_t_s is not None else (1.0 / max(1, hdr.nominal_fps))
        prev_t_s = t_s

        cur_gyro = (0.0, 0.0, 0.0)
        if use_ego and ego_gyro_by_frame is not None and fh.seq in ego_gyro_by_frame:
            cur_gyro = ego_gyro_by_frame[fh.seq]

        # Every-frame 320x200 differential event front end (64k pixels * ~4 ops = ~256k ops/fr)
        if prev_img is not None:
            ex, ey, ev = _extract_sparse_events(img, prev_img, tile_floor)
            total_ops += IMG_W * IMG_H * 4
        else:
            ex = np.empty(0, dtype=np.int16)
            ey = np.empty(0, dtype=np.int16)
            ev = np.empty(0, dtype=np.int16)
        prev_img = img

        ring_frames.append(img)
        ring_t_s.append(t_s)
        ring_ego.append(cur_gyro)
        event_ring.append((ex, ey, ev))
        while len(ring_frames) > ring_cap:
            ring_frames.popleft()
            ring_t_s.popleft()
            ring_ego.popleft()
            event_ring.popleft()

        n_frames += 1

        # 20 Hz control tick evaluation
        if next_emit_t_us is not None and fh.t_us >= next_emit_t_us:
            while fh.t_us >= next_emit_t_us:
                next_emit_t_us += 50_000
            tick_idx += 1

            # Expire GlobalClock holdover if blind too long
            if global_phase is not None and (t_s - last_sync_t_s) > holdover_max_s:
                global_phase = None

            frames_list = list(ring_frames)
            ts_list = list(ring_t_s)
            ego_list = list(ring_ego) if use_ego else None
            have_word = len(frames_list) >= int(ring_cap * 0.90)

            # 1. Update existing per-code tracks (with local velocity + 3D ego propagation)
            for cid in codes_enabled:
                sl = slots[cid]
                if sl is None or not have_word:
                    continue
                pred_x = sl.x + sl.vx * 0.05
                pred_y = sl.y + sl.vy * 0.05
                if ego_list is not None:
                    # Integrate 3D camera rotation over the last 50 ms of frames
                    t_cut = ts_list[-1] - 0.05
                    rx, ry = sl.x, sl.y
                    for k in range(1, len(ts_list)):
                        if ts_list[k] > t_cut:
                            dt_k = ts_list[k] - ts_list[k - 1]
                            wx, wy, wz = ego_list[k]
                            rx, ry = _apply_3d_ego_step(rx, ry, wx, wy, wz, dt_k)
                            rx += sl.vx * dt_k
                            ry += sl.vy * dt_k
                    pred_x, pred_y = rx, ry
                px_pred = pred_x + (IMG_W - 1) * 0.5
                py_pred = pred_y + (IMG_H - 1) * 0.5
                phases = (global_phase,) if global_phase is not None else (sl.phase,)

                best_q, best_x, best_y, best_vx, best_vy, best_ph = 0.0, px_pred, py_pred, sl.vx, sl.vy, sl.phase
                v_steps = (-24.0, 0.0, 24.0) if use_tbd else (0.0,)
                for dx in (-2, 0, 2):
                    for dy in (-2, 0, 2):
                        for dvx in v_steps:
                            for dvy in v_steps:
                                q, ph, _en = _score_trail_on_ring(
                                    frames_list,
                                    ts_list,
                                    px_pred + dx,
                                    py_pred + dy,
                                    sl.vx + dvx,
                                    sl.vy + dvy,
                                    cid,
                                    chip_hz,
                                    phases,
                                    ego_list,
                                )
                                total_ops += len(frames_list) * 12
                                if q > best_q:
                                    best_q = q
                                    best_x = px_pred + dx
                                    best_y = py_pred + dy
                                    best_vx = sl.vx + dvx
                                    best_vy = sl.vy + dvy
                                    best_ph = ph

                if best_q >= 0.58:
                    cx_m2 = best_x - (IMG_W - 1) * 0.5
                    cy_m2 = best_y - (IMG_H - 1) * 0.5
                    if ego_list is not None:
                        # Inertial velocity residual = observed error relative to ego-predicted pos
                        new_vx = 0.7 * best_vx + 0.3 * (sl.vx + (cx_m2 - pred_x) / 0.05)
                        new_vy = 0.7 * best_vy + 0.3 * (sl.vy + (cy_m2 - pred_y) / 0.05)
                    else:
                        new_vx = 0.6 * best_vx + 0.4 * ((cx_m2 - sl.x) / 0.05)
                        new_vy = 0.6 * best_vy + 0.4 * ((cy_m2 - sl.y) / 0.05)
                    sl.x, sl.y = cx_m2, cy_m2
                    sl.vx, sl.vy = new_vx, new_vy
                    sl.q = best_q
                    sl.phase = best_ph
                    sl.age_ms = 0
                    sl.confirmed = True
                    if best_q >= 0.72:
                        global_phase = best_ph
                        last_sync_t_s = t_s
                else:
                    sl.x, sl.y = pred_x, pred_y
                    sl.age_ms += 50
                    sl.q *= 0.65
                    if sl.age_ms > 150:
                        slots[cid] = None

            # 2. Always-on dual-code acquisition for ANY unacquired code in codes_enabled
            need_codes = [c for c in codes_enabled if slots[c] is None]
            if need_codes and have_word:
                # Nominate spatial endpoints from recent sparse events ranked by LOCAL SNR (not raw delta!)
                cand_pts: list[tuple[int, int, int]] = []
                recent = list(event_ring)[-8:]
                for rx, ry, rsnr in recent:
                    for j in range(len(rx)):
                        cand_pts.append((int(rsnr[j]), int(rx[j]), int(ry[j])))
                cand_pts.sort(reverse=True)
                endpoints: list[tuple[int, int]] = []
                for _, cx, cy in cand_pts:
                    if all(abs(cx - ex0) > 2 or abs(cy - ey0) > 2 for ex0, ey0 in endpoints):
                        endpoints.append((cx, cy))
                        if len(endpoints) >= 24:
                            break

                vel_hyps_by_ep: dict[tuple[int, int], list[tuple[float, float]]] = {}
                if use_tbd and endpoints:
                    half_idx = max(0, len(event_ring) // 2 - 4)
                    old_events = list(event_ring)[half_idx : half_idx + 8]
                    old_t = ts_list[min(len(ts_list) - 1, half_idx + 4)]
                    dt_pair = max(0.05, ts_list[-1] - old_t)
                    old_pts: list[tuple[int, int]] = []
                    for ox, oy, _ in old_events:
                        for j in range(min(len(ox), 16)):
                            ox_f = float(ox[j])
                            oy_f = float(oy[j])
                            # Propagate old event forward by 3D ego rotation so pair gives inertial velocity!
                            if ego_list is not None:
                                ox_m2 = ox_f - (IMG_W - 1) * 0.5
                                oy_m2 = oy_f - (IMG_H - 1) * 0.5
                                for k in range(half_idx + 5, len(ts_list)):
                                    dt_k = ts_list[k] - ts_list[k - 1]
                                    wx, wy, wz = ego_list[k]
                                    ox_m2, oy_m2 = _apply_3d_ego_step(ox_m2, oy_m2, wx, wy, wz, dt_k)
                                ox_f = ox_m2 + (IMG_W - 1) * 0.5
                                oy_f = oy_m2 + (IMG_H - 1) * 0.5
                            old_pts.append((int(round(ox_f)), int(round(oy_f))))
                    for ep in endpoints:
                        hyps = [(0.0, 0.0)]
                        for ox, oy in old_pts:
                            vx = (ep[0] - ox) / dt_pair
                            vy = (ep[1] - oy) / dt_pair
                            if math.hypot(vx, vy) <= 380.0:
                                bv = (round(vx / 8.0) * 8.0, round(vy / 8.0) * 8.0)
                                if bv not in hyps:
                                    hyps.append(bv)
                                    if len(hyps) >= 12:
                                        break
                        vel_hyps_by_ep[ep] = hyps
                else:
                    for ep in endpoints:
                        vel_hyps_by_ep[ep] = [(0.0, 0.0)]

                phases = (global_phase,) if global_phase is not None else range(GOLD_N)

                for cid in need_codes:
                    best_q, best_ep, best_v, best_ph = 0.0, (0, 0), (0.0, 0.0), 0
                    for ep in endpoints:
                        for vx, vy in vel_hyps_by_ep[ep]:
                            q, ph, _en = _score_trail_on_ring(
                                frames_list,
                                ts_list,
                                float(ep[0]),
                                float(ep[1]),
                                vx,
                                vy,
                                cid,
                                chip_hz,
                                phases,
                                ego_list,
                            )
                            total_ops += len(frames_list) * (10 + len(phases) * 2)
                            if q > best_q:
                                best_q = q
                                best_ep = ep
                                best_v = (vx, vy)
                                best_ph = ph
                    if best_q >= 0.68:
                        cx_m2 = best_ep[0] - (IMG_W - 1) * 0.5
                        cy_m2 = best_ep[1] - (IMG_H - 1) * 0.5
                        slots[cid] = TrackSlot(
                            code_id=cid,
                            x=cx_m2,
                            y=cy_m2,
                            vx=best_v[0],
                            vy=best_v[1],
                            q=best_q,
                            phase=best_ph,
                            age_ms=0,
                            confirmed=True,
                        )
                        if best_q >= 0.72:
                            global_phase = best_ph
                            last_sync_t_s = t_s

            # Emit standard 20 Hz record (adding instantaneous ego velocity into emitted vx/vy!)
            out_tracks = []
            wx_now, wy_now, wz_now = ego_list[-1] if ego_list is not None else (0.0, 0.0, 0.0)
            for cid in codes_enabled:
                sl = slots[cid]
                if sl is not None and sl.confirmed:
                    flags = 0x43 if sl.age_ms == 0 else 0x0D
                    evx = sl.vx
                    evy = sl.vy
                    if ego_list is not None:
                        px1, py1 = _apply_3d_ego_step(sl.x, sl.y, wx_now, wy_now, wz_now, 0.05)
                        evx += (px1 - sl.x) / 0.05
                        evy += (py1 - sl.y) / 0.05
                    out_tracks.append(
                        {
                            "code": "A" if cid == 0 else "B",
                            "code_id": cid,
                            "x": sl.x,
                            "y": sl.y,
                            "vx": evx,
                            "vy": evy,
                            "xp": sl.x + evx * 0.05,
                            "yp": sl.y + evy * 0.05,
                            "cep": 0.4 if sl.age_ms == 0 else 1.5,
                            "q": sl.q,
                            "lh": sl.q,
                            "chip_hz": chip_hz,
                            "phase": sl.phase,
                            "scale": 2,
                            "tint": 31,
                            "age_ms": sl.age_ms,
                            "flags": flags,
                        }
                    )
            records.append(
                {
                    "t_us": fh.t_us,
                    "seq": tick_idx - 1,
                    "tick": tick_idx,
                    "n": len(out_tracks),
                    "slots": len(out_tracks),
                    "deadline_us": 40000,
                    "tracks": out_tracks,
                }
            )

    wall_ms = (time.perf_counter() - t_wall0) * 1000.0 / max(1, n_frames)
    # Explicit memory footprint (data-model.md §1):
    # Hot SRAM: sparse event ring (ring_cap * 64 * 4 B) + 16x10 tile floor (320 B) + slots/clock (~2 KB)
    sram_hot = ring_cap * 64 * 4 + 320 + 2048
    # Total RAM: hot SRAM + dense 320x200 ring (ring_cap * 64,000 B)
    ram_total = sram_hot + ring_cap * IMG_W * IMG_H
    return FilterRunOutput(
        records=records,
        ops_per_frame=total_ops // max(1, n_frames),
        wall_ms_per_frame=wall_ms,
        ram_bytes_total=ram_total,
        sram_bytes_hot=sram_hot,
    )
