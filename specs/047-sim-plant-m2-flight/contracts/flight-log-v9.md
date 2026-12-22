# Contract — Flight Log v9 (Self-Contained M1 & M2 Virtual-Target Format)

**Feature**: `047-sim-plant-m2-flight` · **Date**: `2026-12-16` · **Governs**: `xiao/include/flight_log_format.h`, `xiao/src/flight_log.cpp`, `xiao/src/msplink.cpp`, `src/analytics/flightlog_decode.py`, `xiao/web/flight_logger.html`, `tools/renderer.cc`, `tests/flightlog_roundtrip_tests.cc`

---

## 1. Versioning & Fail-Loud Policy (Constitution V)

- `kMagic` = `0x314C4641u` (`"AFL1"` little-endian).
- `kFormatVersion` = **`9`** (was `8`).
- `kMinSupportedVersion` = `6` (C++ `StreamWalker` decodes v6–v9; `flightlog_decode.py` decodes v5–v9).
- Unknown `format_version`, bad `magic`, `scale_table_crc` mismatch, zero scale entry, slot-name hash mismatch against `layout_signature`, unknown record type byte, or truncated record MUST abort with a clear error message — never best-effort parse.

---

## 2. Mode-Parameterized `FileHeader` (Layout v7: 49 M1 / 70 M2 Inputs)

`FileHeader` retains its v6+ self-describing structure; only compile-time input block selection varies between M1 (`AUTOC_MODE_PATHGEN`, default) and M2 (`AUTOC_MODE_TRACKER`):

| Compile Mode | `kNumInputs` | `kNumOutputs` | `layout_version` | `layout_signature` | `input_names` source |
|---|---:|---:|---:|---|---|
| `AUTOC_MODE_PATHGEN` (M1) | `49` | `3` | `7` | `kNNInputLayoutSignature` | `kPathgenInputMeta` |
| `AUTOC_MODE_TRACKER` (M2) | `70` | `3` | `7` | `kTrackerInputLayoutSignature` | `kTrackerInputMeta` |

### M2 Input Quantization Scales (`defaultScaleTable()` under `AUTOC_MODE_TRACKER`, enum-indexed)
- `BEACON_L_X_TM5..BEACON_L_Y_NOW` & `BEACON_R_X_TM5..BEACON_R_Y_NOW`: `kScaleNN4` (`8192.0f`, `±4.0 rad`, `0.007°` res)
- `BEACON_L_CEP_TM5..NOW` & `BEACON_R_CEP_TM5..NOW`: `kScaleNN4` (`8192.0f`, covers `[0, 1.5]` sentinel cleanly)
- `BEACON_PAIR_SPAN_TM5..NOW`: `kScaleNN4` (`8192.0f`, normalized log-span)
- `SPAN_RATE`: `kScaleNN8` (`4096.0f`, `±8.0` normalized rate)
- `TARGET_TILT_SIN`, `TARGET_TILT_COS`, `TIME_SINCE_SEEN`: `kScaleUnit` (`32767.0f`, `[-1, +1]`)
- `CraftCommonInputs` tail (24 slots), `outputs[3]`, `pos[3]`, `vel[3]`, `rabbit[3]`, `step_score`: identical scales to M1 (`scaleTableComplete` asserted non-zero on every slot).

---

## 3. `EngageHeader` v9 (50 Bytes Packed)

Appends 12 bytes to frozen `EngageHeaderV8` (38 B) once per span:

| Offset | Type | Field | Semantics |
|---:|---|---|---|
| `0` | `uint8_t` | `type` | `kEngageHeader (0x02)` |
| `1..37` | *(frozen v8)* | `engage_timestamp_ms`, `span_id`, `origin_ned[3]`, `floor_z_ned`, `ceiling_z_ned`, `path_index`, `wind_snapshot_ned[2]`, `wind_snapshot_flags` | Unchanged from v8 |
| `38` | `int32_t` | **`source_scenario_index`** | Exact M1 scenario/arena ID (`0..293`) in M2 virtual-target mode; **`-1`** in M1 |
| `42` | `uint8_t[8]` | **`source_library_id[8]`** | First 8 bytes of SHA-256 of the source `.srctraj.zst` in M2; all `0x00` in M1 |

`static_assert(sizeof(EngageHeader) == 50);` (frozen `EngageHeaderV7 == 29`, `EngageHeaderV8 == 38` kept for multi-version `StreamWalker`).

---

## 4. `TickRecord` v9 (`156 B` M1 / `198 B` M2, Packed)

Appends 8 bytes to frozen `TickRecordV7` (`148 B` M1 / `190 B` M2):

| Section | Type | Field | Semantics |
|---|---|---|---|
| *(v7 prefix)* | *(packed)* | `type`, `timestamp_ms`, `tick_counter`, `inputs[kNumInputs]`, `outputs[3]`, `pos[3]`, `vel[3]`, `rabbit[3]`, `recurrent_reset`, `path_index`, `rc_sent[3]`, `state_valid`, `step_score`, `inav_timestamp_us`, `status_flags` | Unchanged from v7/v8. **`rabbit[3]`** stores virtual target 3D NED position (`m`, scale `kScalePosM`) in BOTH M1 and M2 (`step_score = 0.0f` in M2 where `FitnessComputer` is absent). |
| **v9 tail (+8 B)** | `int16_t[4]` | **`target_quat[4]`** | Virtual target body→world unit Hamilton quaternion `(w, x, y, z)` scaled by `kScaleUnit (32767.0f)`. Identity `(32767, 0, 0, 0)` in M1; exact virtual target orientation in M2. |

### `status_flags` Bit 25 Addition (`0 B` Per-Tick Overhead)
- `constexpr uint32_t kStatusVirtualHullContact = (1u << 25);`
- Set on any M2 virtual-target tick where `(target_pos - craft_pos).norm() < 1.0f` (`FR-024`). Never triggers a disengage; preserved for post-flight virtual-intercept scoring.

### QSPI Flash Duration Budget Check
- `kFlashLogRegionBytes = 2,097,152 B` (`2 MB`), `kBudgetTicks = 7,200` (two 3-min spans @ 20 Hz), `70%` limit = `1,468,006 B` (`≤ 203 B/tick`).
- M1 v9 (`49` inputs): `156 B × 7,200 = 1,123,200 B` (**`53.6%`** — PASS).
- M2 v9 (`70` inputs): `198 B × 7,200 = 1,425,600 B` (**`68.0%`** — PASS).

---

## 5. Decoder & Renderer Contract

1. **`src/analytics/flightlog_decode.py`:**
   - Supports `v5, v6, v7, v8, v9`.
   - Prints `source_scenario_index` + hex `source_library_id` in span headers for v9 spans (`source_scenario_index >= 0`).
   - Emits CSV columns `target_qw, target_qx, target_qy, target_qz` (decoded via `÷ 32767.0`) and `virtual_hull_contact` (`(status_flags >> 25) & 1`) for v9 logs alongside existing `rabbit_n/e/d` and dynamic `input_names` (`49` M1 or `70` M2).
2. **`xiao/web/flight_logger.html`:** Mirrors `v9` `EngageHeader` (+12 B) and `TickRecord` (+8 B `target_quat[4]`) decoding so browser downloads work identically for both M1 and M2 logs.
3. **`tools/renderer.cc` (`-x` flight-log playback):** Reads v6–v9 logs cleanly; for M2 v9 logs (`num_inputs == TRACKER_NN_INPUT_COUNT` or `source_scenario_index >= 0`), renders the virtual target ribbon + wingtip orientation from `rabbit[3]` + `target_quat[4]` with zero external S3 or `.srctraj.zst` lookup.
4. **`tests/flightlog_roundtrip_tests.cc` (+ `-DAUTOC_MODE_TRACKER` target `flightlog_roundtrip_m2_tests`):** Verifies round-trip encode/decode + `StreamWalker` framing for BOTH M1 (`49` inputs) v9 and M2 (`70` inputs) v9 streams (including `source_scenario_index`, `source_library_id`, `rabbit`, `target_quat[4]`, and `kStatusVirtualHullContact`), plus backward-read verification of frozen v6/v7/v8 fixtures.
