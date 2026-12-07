"""Extractor for the "autoc-nn-architecture" projection (architecture/v0).

Parses the compile-time neural network input contracts, shared CraftCommonInputs
tail, FNV-1a 64 layout signatures, dual-mode RNN topologies (M1 Pathgen vs M2
Tracker), output heads, and downstream codegen/flight consumers directly from
request.root.

Deterministic and read-only.
"""

import os
import re

from projections import request, result


ROOT = request.root


def read_text(relpath):
    full = os.path.join(ROOT, relpath)
    if os.path.isfile(full):
        with open(full, "r", encoding="utf-8", errors="replace") as f:
            return f.read()
    return None


def find_scalar(text, pattern, default=None):
    if not text:
        return default
    m = re.search(pattern, text)
    return m.group(1).strip() if m else default


def clean_data(d):
    return {k: v for k, v in d.items() if v is not None and v != ""}


def fnv1a_64_layout_sig(slot_names, version):
    h = 0xCBF29CE484222325
    mask = 0xFFFFFFFFFFFFFFFF
    prime = 0x100000001B3
    for name in slot_names:
        for ch in name.encode("ascii"):
            h = ((h ^ ch) * prime) & mask
        h = ((h ^ 0) * prime) & mask
    for shift in (0, 8, 16, 24):
        h = ((h ^ ((version >> shift) & 0xFF)) * prime) & mask
    return f"0x{h:016x}"


def parse_macro_meta(text, macro_name):
    """Parse #define CRAFT_COMMON_INPUT_META ... multi-line macro entries."""
    m = re.search(rf"#define\s+{re.escape(macro_name)}\b(.*?)(?=\n\s*\n|\nconstexpr)", text, re.S)
    if not m:
        return []
    body = m.group(1)
    return re.findall(r'\{\s*"([A-Z0-9_]+)"\s*,\s*"([^"]+)"\s*,\s*\d+\s*\}', body)


def parse_meta_table(text, table_name, common_entries):
    """Parse kPathgenInputMeta[] or kTrackerInputMeta[] expanding CRAFT_COMMON_INPUT_META."""
    m = re.search(rf"constexpr\s+SensorInputMeta\s+{re.escape(table_name)}\[\]\s*=\s*\{{(.*?)\}};", text, re.S)
    if not m:
        return []
    body = m.group(1)
    entries = []
    # Walk tokens in order: either {"NAME", "disp", w} or CRAFT_COMMON_INPUT_META
    for tok in re.finditer(r'\{\s*"([A-Z0-9_]+)"\s*,\s*"([^"]+)"\s*,\s*\d+\s*\}|CRAFT_COMMON_INPUT_META', body):
        if tok.group(0) == "CRAFT_COMMON_INPUT_META":
            entries.extend(common_entries)
        else:
            entries.append((tok.group(1), tok.group(2)))
    return entries


def parse_lag_array(text, name):
    m = re.search(rf"constexpr\s+int\s+{re.escape(name)}\[\d+\]\s*=\s*\{{([^}}]+)\}}", text)
    if not m:
        return None
    nums = [n.strip() for n in m.group(1).split(",") if n.strip()]
    return ", ".join(nums) + " ms"


def calc_weights(in_sz, h1, h2, out_sz, rec_h1=False, rec_h2=True, rec_out=False):
    w = (in_sz * h1 + h1) + (h1 * h2 + h2) + (h2 * out_sz + out_sz)
    if rec_h1:
        w += h1 * h1
    if rec_h2:
        w += h2 * h2
    if rec_out:
        w += out_sz * out_sz
    return w


nn_inputs_h = read_text("include/autoc/nn/nn_inputs.h") or ""
topology_h = read_text("include/autoc/nn/topology.h") or ""
aircraft_h = read_text("include/autoc/eval/aircraft_state.h") or ""
selection_h = read_text("include/autoc/eval/selection.h") or ""
evaluator_cc = read_text("src/nn/evaluator.cc") or ""
nn2cpp_cc = read_text("tools/nn2cpp.cc") or ""
flight_log_h = read_text("xiao/include/flight_log_format.h") or ""
msplink_cpp = read_text("xiao/src/msplink.cpp") or ""

layout_ver = int(find_scalar(nn_inputs_h, r"kNNHistoryLayoutVersion\s*=\s*(\d+)", "0"))
target_lags = parse_lag_array(nn_inputs_h, "kNNHistoryLagsMsec")
craft_lags = parse_lag_array(nn_inputs_h, "kNNCraftHistoryLagsMsec")

common_entries = parse_macro_meta(nn_inputs_h, "CRAFT_COMMON_INPUT_META")
pathgen_entries = parse_meta_table(nn_inputs_h, "kPathgenInputMeta", common_entries)
tracker_entries = parse_meta_table(nn_inputs_h, "kTrackerInputMeta", common_entries)

common_names = [n for n, _ in common_entries]
pathgen_names = [n for n, _ in pathgen_entries]
tracker_names = [n for n, _ in tracker_entries]

m1_in = len(pathgen_names)
m2_in = len(tracker_names)
common_sz = len(common_names)

h1_sz = int(find_scalar(topology_h, r"NN_HIDDEN1_SIZE\s*=\s*(\d+)", "32"))
h2_sz = int(find_scalar(topology_h, r"NN_HIDDEN2_SIZE\s*=\s*(\d+)", "16"))
m1_out = int(find_scalar(topology_h, r"NN_OUTPUT_COUNT\s*=\s*(\d+)", "3"))
m1_topo_str = find_scalar(topology_h, r'NN_TOPOLOGY_STRING\s*=\s*"([^"]+)"', f"{m1_in},{h1_sz},{h2_sz}r,{m1_out}")
m2_topo_str = find_scalar(topology_h, r'TRACKER_NN_TOPOLOGY_STRING\s*=\s*"([^"]+)"', f"{m2_in},{h1_sz},{h2_sz}r,3")

m2_ctrl_out = int(find_scalar(topology_h, r"TRACKER_NN_CONTROL_OUTPUT_COUNT\s*=\s*(\d+)", "3"))
has_aux_head = "kNumSpanAuxOutputs" in topology_h and (
    "TRACKER_NN_CONTROL_OUTPUT_COUNT + kNumSpanAuxOutputs" in topology_h
    or "kNumSpanAuxOutputs" in aircraft_h
)
m2_out = 7 if has_aux_head else m2_ctrl_out

m1_weights = calc_weights(m1_in, h1_sz, h2_sz, m1_out)
m2_weights = calc_weights(m2_in, h1_sz, h2_sz, m2_out)

m1_sig = fnv1a_64_layout_sig(pathgen_names, layout_ver) if pathgen_names else None
m2_sig = fnv1a_64_layout_sig(tracker_names, layout_ver) if tracker_names else None

# Normalization scales
scale_cruise = find_scalar(nn_inputs_h, r"kCruiseSpeed_mps\s*=\s*([0-9.]+)")
scale_bnd = find_scalar(nn_inputs_h, r"kDistToBoundaryScale_m\s*=\s*([0-9.]+)")
scale_dist = find_scalar(nn_inputs_h, r"kTargetDistScale_m\s*=\s*([0-9.]+)")
scale_close = find_scalar(nn_inputs_h, r"kClosingRateScale_mps\s*=\s*([0-9.]+)")
scale_gyro = find_scalar(nn_inputs_h, r"kGyroScale_radps\s*=\s*([0-9.]+)")
scale_accel = find_scalar(nn_inputs_h, r"kAccelScale_g\s*=\s*([0-9.]+)")
scale_tss = find_scalar(nn_inputs_h, r"kTimeSinceSeenScale_s\s*=\s*([0-9.]+)")
scale_energy = find_scalar(nn_inputs_h, r"kEnergyScale_m\s*=\s*([0-9.]+)")
scale_sgrad = find_scalar(nn_inputs_h, r"kScoreGradScale\s*=\s*([0-9.]+)")

entities = {}
relationships = []


def add_edge(kind, src, dst, data=None):
    if src in entities and dst in entities:
        rel = {
            "id": f"{kind}:{src}->{dst}",
            "kind": kind,
            "from": src,
            "to": dst,
        }
        if data:
            rel["data"] = data
        relationships.append(rel)


def slot_range(names, candidates):
    idxs = [i for i, n in enumerate(names) if n in candidates]
    if not idxs:
        return None
    return f"{idxs[0]}..{idxs[-1]}" if idxs[0] != idxs[-1] else f"{idxs[0]}"


# --- 1. Layout & Signature Contract ---
flog_ver = find_scalar(flight_log_h, r"FLIGHT_LOG_FORMAT_VERSION\s*=\s*(\d+)")
entities["layout:contract"] = {
    "kind": "contract",
    "label": "NN Input Layout Contract",
    "data": clean_data({
        "layoutVersion": f"v{layout_ver}",
        "targetHistoryLags": target_lags,
        "craftHistoryLags": craft_lags,
        "m1Signature": m1_sig,
        "m2Signature": m2_sig,
        "commonTailSlots": f"{common_sz} floats (embedded tail in both modes)",
        "flightLogVersion": f"v{flog_ver}" if flog_ver else None,
    }),
    "evidence": [
        {"kind": "file", "source": "include/autoc/nn/nn_inputs.h"},
        {"kind": "file", "source": "xiao/include/flight_log_format.h"},
    ],
}

# --- 2. M1 Target Input Blocks ---
m1_dir_slots = [n for n in pathgen_names if n.startswith(("TARGET_X_", "TARGET_Y_", "TARGET_Z_"))]
m1_rng_slots = [n for n in pathgen_names if n.startswith(("DIST_TM", "DIST_NOW")) or n == "CLOSING_RATE"]

entities["m1_in:target_direction"] = {
    "kind": "m1_input",
    "label": "M1 Target Direction Cosines",
    "data": clean_data({
        "slots": f"{slot_range(pathgen_names, set(m1_dir_slots))} ({len(m1_dir_slots)} floats)",
        "channels": "target_x[6], target_y[6], target_z[6] (unit body vector)",
        "lags": target_lags,
    }),
    "evidence": [{"kind": "file", "source": "include/autoc/nn/nn_inputs.h"}],
}

entities["m1_in:range_closure"] = {
    "kind": "m1_input",
    "label": "M1 Range & Closing Rate",
    "data": clean_data({
        "slots": f"{slot_range(pathgen_names, set(m1_rng_slots))} ({len(m1_rng_slots)} floats)",
        "distNorm": f"dist[6] / {scale_dist} m" if scale_dist else "dist[6]",
        "closingRateNorm": f"closing_rate / {scale_close} m/s" if scale_close else "closing_rate",
    }),
    "evidence": [{"kind": "file", "source": "include/autoc/nn/nn_inputs.h"}],
}

# --- 3. M2 Tracker Input Blocks ---
m2_bl_slots = [n for n in tracker_names if n.startswith("BEACON_L_")]
m2_br_slots = [n for n in tracker_names if n.startswith("BEACON_R_")]
m2_der_slots = [n for n in tracker_names if n.startswith(("BEACON_PAIR_SPAN_", "SPAN_RATE", "TARGET_TILT_"))]
m2_tss_slots = [n for n in tracker_names if n == "TIME_SINCE_SEEN"]

entities["m2_in:beacon_left"] = {
    "kind": "m2_input",
    "label": "M2 Left Beacon History",
    "data": clean_data({
        "slots": f"{slot_range(tracker_names, set(m2_bl_slots))} ({len(m2_bl_slots)} floats)",
        "channels": "beacon_l_{x, y, cep}[6] (equidistant rad + CEP)",
        "lags": target_lags,
    }),
    "evidence": [{"kind": "file", "source": "include/autoc/nn/nn_inputs.h"}],
}

entities["m2_in:beacon_right"] = {
    "kind": "m2_input",
    "label": "M2 Right Beacon History",
    "data": clean_data({
        "slots": f"{slot_range(tracker_names, set(m2_br_slots))} ({len(m2_br_slots)} floats)",
        "channels": "beacon_r_{x, y, cep}[6] (equidistant rad + CEP)",
        "lags": target_lags,
    }),
    "evidence": [{"kind": "file", "source": "include/autoc/nn/nn_inputs.h"}],
}

entities["m2_in:derived_perceptual"] = {
    "kind": "m2_input",
    "label": "M2 Derived Pair Features",
    "data": clean_data({
        "slots": f"{slot_range(tracker_names, set(m2_der_slots))} ({len(m2_der_slots)} floats)",
        "channels": "beacon_pair_span[6] (rad), span_rate (rad/s), target_tilt_{sin, cos}",
        "rangeProxy": "inferred from 0.772 m wingtip pair subtended span",
    }),
    "evidence": [{"kind": "file", "source": "include/autoc/nn/nn_inputs.h"}],
}

entities["m2_in:target_lost"] = {
    "kind": "m2_input",
    "label": "M2 Target-Lost Cue",
    "data": clean_data({
        "slots": f"{slot_range(tracker_names, set(m2_tss_slots))} ({len(m2_tss_slots)} float)",
        "channel": f"time_since_seen = tanh(t / {scale_tss} s)" if scale_tss else "time_since_seen",
    }),
    "evidence": [{"kind": "file", "source": "include/autoc/nn/nn_inputs.h"}],
}

# --- 4. Shared CraftCommonInputs Tail ---
att_slots = [n for n in common_names if n.startswith("QUAT_") or n == "AIRSPEED"]
gyro_slots = [n for n in common_names if n.startswith("GYRO_")]
accel_slots = [n for n in common_names if n.startswith("ACCEL_")]
bnd_slots = [n for n in common_names if n in ("BOUNDARY_CLOSURE_RATE", "DIST_TO_BOUNDARY", "INWARD_BODY_X", "INWARD_BODY_Y", "INWARD_BODY_Z")]
energy_grad_slots = [n for n in common_names if n == "SPECIFIC_ENERGY" or n.startswith("SCORE_GRAD_")]

entities["common_in:attitude_airspeed"] = {
    "kind": "common_input",
    "label": "Craft Attitude & Airspeed",
    "data": clean_data({
        "width": f"{len(att_slots)} floats (shared tail)",
        "channels": "quat_{w,x,y,z} (FRD), airspeed",
        "airspeedNorm": f"v / {scale_cruise} m/s" if scale_cruise else None,
    }),
    "evidence": [{"kind": "file", "source": "include/autoc/nn/nn_inputs.h"}],
}

entities["common_in:gyro_history"] = {
    "kind": "common_input",
    "label": "Craft Gyro + 2-Lag History",
    "data": clean_data({
        "width": f"{len(gyro_slots)} floats (shared tail)",
        "channels": "gyro_{p,q,r} x {tm2, tm1, now}",
        "lags": craft_lags,
        "gyroNorm": f"rad/s / {scale_gyro}" if scale_gyro else None,
    }),
    "evidence": [{"kind": "file", "source": "include/autoc/nn/nn_inputs.h"}],
}

entities["common_in:accel_history"] = {
    "kind": "common_input",
    "label": "Craft Specific Force + Z History",
    "data": clean_data({
        "width": f"{len(accel_slots)} floats (shared tail)",
        "channels": "accel_{x,y}, accel_z x {tm2, tm1, now}",
        "accelNorm": f"body specific force / {scale_accel} g" if scale_accel else None,
    }),
    "evidence": [{"kind": "file", "source": "include/autoc/nn/nn_inputs.h"}],
}

entities["common_in:arena_boundary"] = {
    "kind": "common_input",
    "label": "Arena Boundary & Inward Vector",
    "data": clean_data({
        "width": f"{len(bnd_slots)} floats (shared tail)",
        "channels": "boundary_closure_rate, dist_to_boundary, inward_body_{x,y,z}",
        "boundaryNorm": f"tanh(d / {scale_bnd} m)" if scale_bnd else None,
    }),
    "evidence": [{"kind": "file", "source": "include/autoc/nn/nn_inputs.h"}],
}

# Only emit when SPECIFIC_ENERGY / SCORE_GRAD_* exist (present in Layout v4, removed in Layout v5!)
if energy_grad_slots:
    entities["common_in:energy_score_grad"] = {
        "kind": "common_input",
        "label": "Specific Energy & Score Gradient",
        "data": clean_data({
            "width": f"{len(energy_grad_slots)} floats (shared tail)",
            "channels": ", ".join(energy_grad_slots),
            "energyScale": f"{scale_energy} m" if scale_energy else None,
            "scoreGradScale": scale_sgrad,
        }),
        "evidence": [{"kind": "file", "source": "include/autoc/nn/nn_inputs.h"}],
    }

# --- 5. Neural Network Core Topologies ---
entities["net:m1_pathgen"] = {
    "kind": "network",
    "label": "M1 Pathgen RNN",
    "data": clean_data({
        "topology": m1_topo_str,
        "inputDim": f"{m1_in} ({m1_in - common_sz} target + {common_sz} common)",
        "hiddenLayers": f"{h1_sz} -> {h2_sz}r (W_hh {h2_sz}x{h2_sz})",
        "outputDim": f"{m1_out} control",
        "weightParams": f"{m1_weights} floats",
    }),
    "evidence": [{"kind": "file", "source": "include/autoc/nn/topology.h"}],
}

entities["net:m2_tracker"] = {
    "kind": "network",
    "label": "M2 Tracker RNN",
    "data": clean_data({
        "topology": m2_topo_str,
        "inputDim": f"{m2_in} ({m2_in - common_sz} perception + {common_sz} common)",
        "hiddenLayers": f"{h1_sz} -> {h2_sz}r (W_hh {h2_sz}x{h2_sz})",
        "outputDim": f"{m2_out} ({m2_ctrl_out} control + {m2_out - m2_ctrl_out} aux)" if has_aux_head else f"{m2_out} control-only",
        "weightParams": f"{m2_weights} floats",
    }),
    "evidence": [{"kind": "file", "source": "include/autoc/nn/topology.h"}],
}

# --- 6. Output Heads ---
entities["out:control_rates"] = {
    "kind": "output",
    "label": "Actuated ACRO Rate Commands",
    "data": {
        "outputs": "out[0] pitch_rate, out[1] roll_rate, out[2] throttle (tanh [-1, 1])",
        "cadence": "20 Hz -> INAV 2 kHz ACRO rate loop",
    },
    "evidence": [{"kind": "file", "source": "include/autoc/nn/topology.h"}],
}

# Only emit when M2 aux predictor head exists (present in Layout v4, removed in Layout v5!)
if has_aux_head:
    entities["out:m2_aux_predictor"] = {
        "kind": "output",
        "label": "M2 Aux Span Predictor Head",
        "data": {
            "outputs": "out[3..6]: predicted span @ +50/+100/+150 ms + span_rate",
            "selectionAxis": "prediction_score lexicase axis (non-actuated)",
        },
        "evidence": [
            {"kind": "file", "source": "include/autoc/nn/topology.h"},
            {"kind": "file", "source": "include/autoc/eval/selection.h"},
        ],
    }

# --- 7. Codegen & Embedded Consumers ---
nn2cpp_portable_m2 = "if (unrolled && genome.topology.front() != NN_INPUT_COUNT)" in nn2cpp_cc
msplink_has_energy = "specific_energy" in msplink_cpp or "score_grad_x" in msplink_cpp
entities["consumer:nn2cpp_xiao"] = {
    "kind": "consumer",
    "label": "nn2cpp Codegen & Xiao Firmware",
    "data": clean_data({
        "unrolledDefault": f"M1 pinned to NN_INPUT_COUNT={m1_in} + layout_sig static_assert",
        "portableAnalyticsFlag": "-p supports M1 & M2 topologies" if nn2cpp_portable_m2 else "-p pinned to NN_INPUT_COUNT only",
        "xiaoGatherIncludesEnergyGrad": msplink_has_energy,
        "flightLogHeader": f"v{flog_ver} (carries input_layout_sig + slot names)" if flog_ver else None,
    }),
    "evidence": [
        {"kind": "file", "source": "tools/nn2cpp.cc"},
        {"kind": "file", "source": "xiao/src/msplink.cpp"},
        {"kind": "file", "source": "xiao/include/flight_log_format.h"},
    ],
}

# --- Directed Relationships ---
add_edge("pins_layout", "layout:contract", "net:m1_pathgen")
add_edge("pins_layout", "layout:contract", "net:m2_tracker")
add_edge("pins_signature", "layout:contract", "consumer:nn2cpp_xiao")

add_edge("feeds_m1", "m1_in:target_direction", "net:m1_pathgen")
add_edge("feeds_m1", "m1_in:range_closure", "net:m1_pathgen")

add_edge("feeds_m2", "m2_in:beacon_left", "net:m2_tracker")
add_edge("feeds_m2", "m2_in:beacon_right", "net:m2_tracker")
add_edge("feeds_m2", "m2_in:derived_perceptual", "net:m2_tracker")
add_edge("feeds_m2", "m2_in:target_lost", "net:m2_tracker")

for cid in (
    "common_in:attitude_airspeed",
    "common_in:gyro_history",
    "common_in:accel_history",
    "common_in:arena_boundary",
    "common_in:energy_score_grad",
):
    if cid in entities:
        add_edge("feeds_shared", cid, "net:m1_pathgen")
        add_edge("feeds_shared", cid, "net:m2_tracker")

add_edge("commands", "net:m1_pathgen", "out:control_rates")
add_edge("commands", "net:m2_tracker", "out:control_rates")
if "out:m2_aux_predictor" in entities:
    add_edge("predicts_span", "net:m2_tracker", "out:m2_aux_predictor")

add_edge("compiles_for_flight", "net:m1_pathgen", "consumer:nn2cpp_xiao")
add_edge("exports_portable", "net:m2_tracker", "consumer:nn2cpp_xiao")

result(schema="architecture/v0", entities=entities, relationships=relationships)
