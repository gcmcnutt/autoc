"""Extractor for the "autoc-ini-profiles" projection (database/v0).

Compares M1 and M2 .ini profiles side by side against the AutocConfig X-macro
schema (include/autoc/util/config.h):
  - autoc-tracker.ini (M2 Train)
  - autoc-eval-tracker.ini (M2 Eval)
  - autoc-eval-tracker-visual.ini (M2 Visual Eval)
  - autoc-basic-m2.ini (M2 Smoke)
  - autoc.ini (M1 Train — parity reference)
  - autoc-eval.ini (M1 Eval — parity reference)
  - AutocConfig (config.h X-macro key contract)

Deterministic and read-only: reads exclusively from request.root.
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


def parse_ini(text):
    out = {}
    if not text:
        return out
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith(("#", ";", "[")) or "=" not in line:
            continue
        k, v = line.split("=", 1)
        for sep in ("#", ";"):
            if sep in v:
                v = v.split(sep, 1)[0]
        out[k.strip()] = v.strip()
    return out


def parse_xmacro_config(text):
    if not text:
        return {}
    defaults = {}
    for raw in text.splitlines():
        line = raw.split("//", 1)[0].strip()
        dm = re.match(r"^(?:double|int|bool|std::string|unsigned\s+short)\s+(\w+)\s*=\s*([^;]+);", line)
        if dm:
            defaults[dm.group(1)] = dm.group(2).strip()
    out = {}
    for m in re.finditer(r'X\(\s*([^,]+?)\s*,\s*(\w+)\s*,\s*"([^"]+)"\s*\)', text):
        ftype, field, key = m.group(1).strip(), m.group(2).strip(), m.group(3).strip()
        out[key] = (ftype, defaults.get(field, ""))
    return out


# Ordered (key, category) list covering M1<->M2 parity, 046 camera/signal/acq
# updates, source trajectories, scenario budgets, and crash/objective knobs.
FOCUS_KEYS = [
    # Mode & Source Library
    ("Mode", "mode"),
    ("S3Bucket", "mode"),
    ("TrackerSourceBucket", "source"),
    ("TrackerSourceRun", "source"),
    ("TrackerChaseUseSourceScenarioSeed", "source"),
    # Scenario & Evolution Scale
    ("PopulationSize", "evol"),
    ("NumberOfGenerations", "evol"),
    ("ExpectedScenarioCount", "scenario"),
    ("WindScenarios", "scenario"),
    ("AeroStandardPath3", "scenario"),
    ("RandomPathSeedA", "scenario"),
    ("SelectionMode", "evol"),
    ("EnablePredictorHead", "evol"),
    ("ControlEffortTiebreak", "evol"),
    ("ControlEffortSlewTau", "evol"),
    ("InavRcExpo", "evol"),
    ("LexicographicElitismBand", "evol"),
    # Camera Optics & Variations
    ("CameraPixelsH", "optics"),
    ("CameraPixelsV", "optics"),
    ("CameraDegPerPixel", "optics"),
    ("CameraMaxHalfAngleDeg", "optics"),
    ("EnableCameraVariations", "cam-var"),
    ("CameraBoresightSigmaDeg", "cam-var"),
    ("CameraRollSigmaDeg", "cam-var"),
    ("AirframeObstructionEnabled", "optics"),
    # 046 Composable Signal Fidelity
    ("TrackerSignalMode", "signal"),
    ("SignalLayerSnrQuality", "signal"),
    ("SignalLayerAcquisition", "signal"),
    ("SignalLayerRateSmear", "signal"),
    ("SignalLayerBackdropClutter", "signal"),
    ("SignalHoldMode", "signal"),
    ("SignalQFixThreshold", "signal"),
    ("SignalRateKneeDps", "signal"),
    ("SignalRateMaxDps", "signal"),
    ("SignalTerrainPenaltyDb", "signal"),
    # 042 Acquisition Timings
    ("AcquisitionCodeWordMs", "acq"),
    ("AcquisitionColdMs", "acq"),
    ("AcquisitionHoldMaxMs", "acq"),
    ("AcquisitionCoastWindowMs", "acq"),
    # Objective & Crash Penalties (M1 <-> M2 Parity)
    ("FitGoalAlong", "objective"),
    ("FitDistScaleBehind", "objective"),
    ("FitDistScaleAhead", "objective"),
    ("FitStreakDecayRatio", "objective"),
    ("HullCrashPenaltyFactor", "penalty"),
    ("OobCrashPenaltyWeight", "penalty"),
    ("VariationRampStep", "variation"),
]

# Profiles to extract (only emitted when file exists in the examined revision!)
PROFILES = [
    ("autoc_tracker_ini", "autoc-tracker.ini (M2 Train)", "autoc-tracker.ini"),
    ("autoc_eval_tracker_ini", "autoc-eval-tracker.ini (M2 Eval)", "autoc-eval-tracker.ini"),
    ("autoc_eval_tracker_visual_ini", "autoc-eval-tracker-visual.ini (M2 Visual)", "autoc-eval-tracker-visual.ini"),
    ("autoc_basic_m2_ini", "autoc-basic-m2.ini (M2 Smoke)", "autoc-basic-m2.ini"),
    ("autoc_ini", "autoc.ini (M1 Train Ref)", "autoc.ini"),
    ("autoc_eval_ini", "autoc-eval.ini (M1 Eval Ref)", "autoc-eval.ini"),
]


def format_ini_val(key, val):
    if key == "TrackerSourceRun" and "/" in val:
        # Keep the distinguishing timestamp + file suffix readable without blowing table width
        run_id, fname = val.split("/", 1)
        m = re.search(r"(\d{4}-\d{2}-\d{2}T\d{2}:\d{2})", run_id)
        if m:
            return f"{m.group(1)}/{fname}"
    return val


entities = {}
relationships = []


def add_table(tid, label, source, columns):
    table_id = f"table:{tid}"
    entities[table_id] = {
        "kind": "table",
        "label": label,
        "evidence": [{"kind": "file", "source": source}],
    }
    for col_name, col_type, db_type in columns:
        col_id = f"column:{tid}.{col_name}"
        col_data = {
            "type": col_type,
            "nullable": False,
            "primaryKey": col_name == "Mode",
        }
        if db_type is not None:
            col_data["databaseType"] = db_type
        entities[col_id] = {
            "kind": "column",
            "label": col_name,
            "data": col_data,
            "evidence": [{"kind": "file", "source": source}],
        }
        relationships.append({
            "id": f"contains:{table_id}->{col_id}",
            "kind": "contains",
            "from": table_id,
            "to": col_id,
        })


def add_relation(src_tid, dst_tid, cols, principal_cols):
    src = f"table:{src_tid}"
    dst = f"table:{dst_tid}"
    if src not in entities or dst not in entities:
        return
    if not all(f"column:{src_tid}.{c}" in entities for c in cols):
        return
    if not all(f"column:{dst_tid}.{c}" in entities for c in principal_cols):
        return
    relationships.append({
        "id": f"relation:{src}->{dst}",
        "kind": "relation",
        "from": src,
        "to": dst,
        "data": {
            "columns": cols,
            "principalColumns": principal_cols,
        },
    })


# 1. AutocConfig X-macro schema table
cfg_text = read_text("include/autoc/util/config.h")
cfg_vals = parse_xmacro_config(cfg_text)
if cfg_vals:
    add_table(
        "autoc_config_schema",
        "AutocConfig (config.h X-macro)",
        "include/autoc/util/config.h",
        [
            (
                k,
                f"{cfg_vals[k][0]} = {cfg_vals[k][1]}" if cfg_vals[k][1] else cfg_vals[k][0],
                cat,
            )
            for k, cat in FOCUS_KEYS
            if k in cfg_vals
        ],
    )

# 2. INI profile tables
for tid, label, relpath in PROFILES:
    text = read_text(relpath)
    if text is None:
        continue
    parsed = parse_ini(text)
    cols = []
    for k, cat in FOCUS_KEYS:
        if k in parsed and parsed[k] != "":
            cols.append((k, format_ini_val(k, parsed[k]), cat))
    add_table(tid, label, relpath, cols)

# 3. Cross-profile parity & schema relationships
add_relation("autoc_tracker_ini", "autoc_config_schema", ["Mode"], ["Mode"])
add_relation("autoc_ini", "autoc_config_schema", ["Mode"], ["Mode"])
add_relation("autoc_eval_tracker_ini", "autoc_tracker_ini", ["CameraDegPerPixel"], ["CameraDegPerPixel"])
add_relation("autoc_eval_tracker_visual_ini", "autoc_tracker_ini", ["CameraDegPerPixel"], ["CameraDegPerPixel"])
add_relation("autoc_basic_m2_ini", "autoc_tracker_ini", ["TrackerSourceRun"], ["TrackerSourceRun"])
add_relation("autoc_eval_ini", "autoc_ini", ["OobCrashPenaltyWeight"], ["OobCrashPenaltyWeight"])
add_relation("autoc_tracker_ini", "autoc_ini", ["OobCrashPenaltyWeight"], ["OobCrashPenaltyWeight"])

result(schema="database/v0", entities=entities, relationships=relationships)
