"""Extractor for the "autoc-param-contract" projection (database/v0).

Represents the cross-stack parameter and wire-protocol contracts across:
  - autoc.ini & autoc-eval.ini (INI keys & values)
  - AutocConfig (C++ X-macro defaults)
  - WorkerInit & ScenarioScore (RPC wire-serialized fields)
  - ConeConstants & ScoringParams (scoring/firmware-baked structs)
  - NNEvolveParams (evolution & elitism parameters)
  - InavFwRateGains, hb1_streamer.xml, inav-bench.cfg, inav-hb1.cfg (control parity)

Deterministic and read-only, with git-submodule fallback for crrcsim/ on
historical commits.
"""

import os
import re
import subprocess
import xml.etree.ElementTree as ET

from projections import request, result


ROOT = request.root
REPO = request.get("repository", {})
CHECKOUT = REPO.get("checkout") or ROOT
REV_REF = (REPO.get("revision") or {}).get("ref")

_SUBMODULE_SHA_CACHE = None


def _get_crrcsim_sha():
    global _SUBMODULE_SHA_CACHE
    if _SUBMODULE_SHA_CACHE is not None:
        return _SUBMODULE_SHA_CACHE
    ref = REV_REF or "HEAD"
    try:
        out = subprocess.check_output(
            ["git", "-C", CHECKOUT, "ls-tree", ref, "crrcsim"],
            stderr=subprocess.DEVNULL,
            text=True,
        ).strip()
        parts = out.split()
        if len(parts) >= 3 and parts[1] == "commit":
            _SUBMODULE_SHA_CACHE = parts[2]
            return _SUBMODULE_SHA_CACHE
    except Exception:
        pass
    _SUBMODULE_SHA_CACHE = ""
    return _SUBMODULE_SHA_CACHE


def read_text(relpath):
    full = os.path.join(ROOT, relpath)
    if os.path.isfile(full):
        with open(full, "r", encoding="utf-8", errors="replace") as f:
            return f.read()
    if relpath.startswith("crrcsim/"):
        sub_rel = relpath[len("crrcsim/"):]
        sub_sha = _get_crrcsim_sha()
        sub_repo = os.path.join(CHECKOUT, "crrcsim")
        if sub_sha and os.path.exists(sub_repo):
            try:
                return subprocess.check_output(
                    ["git", "-C", sub_repo, "show", f"{sub_sha}:{sub_rel}"],
                    stderr=subprocess.DEVNULL,
                    text=True,
                )
            except Exception:
                return None
    return None


def parse_ini(text, keys):
    out = {}
    if not text:
        return out
    wanted = set(keys)
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith(("#", ";", "[")) or "=" not in line:
            continue
        k, v = line.split("=", 1)
        k = k.strip()
        if k not in wanted:
            continue
        for sep in ("#", ";"):
            if sep in v:
                v = v.split(sep, 1)[0]
        out[k] = v.strip()
    return out


def parse_inav_profile1(text):
    out = {}
    if not text:
        return out
    in_p1 = False
    wanted = {"rc_expo", "rc_yaw_expo", "roll_rate", "pitch_rate", "manual_rc_expo"}
    for raw in text.splitlines():
        line = raw.strip()
        if line == "control_profile 1":
            in_p1 = True
            continue
        if in_p1 and re.match(r"^(?:control_profile|mixer_profile|battery_profile)\s+\d+$", line):
            break
        if in_p1 and line.startswith("set "):
            m = re.match(r"^set\s+(\w+)\s*=\s*(.+)$", line)
            if m and m.group(1) in wanted:
                out[m.group(1)] = m.group(2).strip()
    return out


def parse_hb1_xml(text):
    out = {}
    if not text:
        return out
    try:
        root = ET.fromstring(text)
    except Exception:
        return out
    node = root.find(".//InavFwRate")
    if node is None:
        return out
    for axis in ("roll", "pitch"):
        el = node.find(axis)
        if el is None:
            continue
        for attr in ("commandScale", "rcExpo", "maxRate", "kP", "kI", "kD", "kFF"):
            if attr in el.attrib:
                out[f"{axis}.{attr}"] = el.attrib[attr]
    return out


def parse_struct_fields(text, struct_name):
    if not text:
        return {}
    m = re.search(rf"\bstruct\s+{re.escape(struct_name)}\s*\{{(.*?)\n\}};", text, re.S)
    if not m:
        return {}
    body = m.group(1)
    fields = {}
    for raw in body.splitlines():
        line = raw.split("//", 1)[0].strip()
        if not line or line.startswith(("static ", "template", "void ", "inline ", "}", "if", "return", "ar(", "mode")):
            continue
        if "(" in line or "{" in line or line.endswith(":"):
            continue
        fm = re.match(r"^([\w:<>]+(?:\s+[\w:<>]+)?)\s+(\w+)(?:\s*=\s*([^;]+))?\s*;$", line)
        if fm:
            ftype, fname, fdef = fm.group(1).strip(), fm.group(2).strip(), (fm.group(3) or "").strip()
            fields[fname] = (ftype, fdef)
    return fields


def parse_serialize_fields(text, struct_name):
    if not text:
        return []
    m = re.search(rf"\bstruct\s+{re.escape(struct_name)}\s*\{{(.*?)\n\}};", text, re.S)
    if not m:
        return []
    body = m.group(1)
    sm = re.search(r"void\s+serialize\s*\([^)]*\)\s*\{(.*?)\n\s*\}", body, re.S)
    if not sm:
        return []
    am = re.search(r"\bar\s*\((.*?)\)\s*;", sm.group(1), re.S)
    if not am:
        return []
    cleaned = re.sub(r"//[^\n]*", "", am.group(1))
    return [tok.strip() for tok in cleaned.split(",") if tok.strip()]


def parse_xmacro_config(text, wanted_keys):
    if not text:
        return {}
    defaults = {}
    for raw in text.splitlines():
        line = raw.split("//", 1)[0].strip()
        dm = re.match(r"^(?:double|int|bool|std::string|unsigned\s+short)\s+(\w+)\s*=\s*([^;]+);", line)
        if dm:
            defaults[dm.group(1)] = dm.group(2).strip()
    out = {}
    wanted = set(wanted_keys)
    for m in re.finditer(r'X\(\s*([^,]+?)\s*,\s*(\w+)\s*,\s*"([^"]+)"\s*\)', text):
        ftype, field, key = m.group(1).strip(), m.group(2).strip(), m.group(3).strip()
        if key in wanted:
            out[key] = (ftype, defaults.get(field, ""))
    return out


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
            "primaryKey": False,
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
    # Only emit relation when all referenced columns actually exist in both tables.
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


INI_KEYS = [
    "SelectionMode",
    "LexicaseEpsilonMode",
    "NNWeightDecay",
    "ControlEffortTiebreak",
    "ControlEffortSlewTau",
    "LexicographicElitismBand",
    "EnableExcessRotationAxis",
    "ExcessRotationAxisMode",
    "FitDistScaleBehind",
    "FitDistScaleAhead",
    "FitConeAngleDeg",
    "FitCoreRadius",
    "FitApexOffset",
    "FitCoreAhead",
    "FitCoreAngleDeg",
    "FitStreakThreshold",
    "FitStreakRampSec",
    "FitStreakMultiplierMax",
    "FitStreakDecayRatio",
]

# 1. autoc.ini
ini_vals = parse_ini(read_text("autoc.ini"), INI_KEYS)
add_table(
    "autoc_ini",
    "autoc.ini (Training)",
    "autoc.ini",
    [(k, ini_vals[k], "INI") for k in INI_KEYS if k in ini_vals],
)

# 2. AutocConfig (X-macro defaults)
cfg_vals = parse_xmacro_config(read_text("include/autoc/util/config.h"), INI_KEYS)
add_table(
    "autoc_config",
    "AutocConfig (config.h)",
    "include/autoc/util/config.h",
    [(k, f"{cfg_vals[k][0]} = {cfg_vals[k][1]}" if cfg_vals[k][1] else cfg_vals[k][0], cfg_vals[k][0])
     for k in INI_KEYS if k in cfg_vals],
)

# 3. WorkerInit (RPC wire struct)
proto_h = read_text("include/autoc/rpc/protocol.h") or ""
wi_fields = parse_struct_fields(proto_h, "WorkerInit")
wi_wire = set(parse_serialize_fields(proto_h, "WorkerInit"))
wi_focus = [
    "fitDistScaleBehind", "fitDistScaleAhead", "fitConeAngleDeg",
    "fitCoreRadius", "fitApexOffset", "fitCoreAhead", "fitCoreAngleDeg",
    "fitStreakThreshold", "fitStreakRampSec", "fitStreakMultiplierMax",
    "fitStreakDecayRatio", "controlEffortSlewTau",
]
add_table(
    "worker_init",
    "RPC WorkerInit (protocol.h)",
    "include/autoc/rpc/protocol.h",
    [(f, f"{wi_fields[f][0]} = {wi_fields[f][1]}" if f in wi_fields and wi_fields[f][1] else wi_fields.get(f, ("double", ""))[0], "cereal-rpc")
     for f in wi_focus if f in wi_wire],
)

# 4. ScenarioScore (RPC score struct)
ss_fields = parse_struct_fields(proto_h, "ScenarioScore")
ss_wire = set(parse_serialize_fields(proto_h, "ScenarioScore"))
ss_focus = [
    "score", "stability_score", "energy_score", "control_effort",
    "excess_rotation", "craft_rotation", "path_rotation", "prediction_score", "crashed",
]
add_table(
    "scenario_score",
    "RPC ScenarioScore (protocol.h)",
    "include/autoc/rpc/protocol.h",
    [(f, ss_fields.get(f, ("gp_fitness", ""))[0], "cereal-rpc") for f in ss_focus if f in ss_wire],
)

# 5. ConeConstants (firmware-baked struct)
cone_h = read_text("include/autoc/eval/cone_constants.h") or ""
cone_fields = parse_struct_fields(cone_h, "ConeConstants")
add_table(
    "cone_constants",
    "ConeConstants (nn2cpp -> xiao)",
    "include/autoc/eval/cone_constants.h",
    [(f, f"{t} = {d}" if d else t, "baked-cpp") for f, (t, d) in cone_fields.items()],
)

# 6. ScoringParams (fitness_decomposition.h)
fd_h = read_text("include/autoc/eval/fitness_decomposition.h") or ""
sp_fields = parse_struct_fields(fd_h, "ScoringParams")
add_table(
    "scoring_params",
    "ScoringParams (fitness_decomposition.h)",
    "include/autoc/eval/fitness_decomposition.h",
    [(f, f"{t} = {d}" if d else t, "eval-struct") for f, (t, d) in sp_fields.items() if f != "flightArena"],
)

# 7. NNEvolveParams (population.h)
pop_h = read_text("include/autoc/nn/population.h") or ""
ep_fields = parse_struct_fields(pop_h, "NNEvolveParams")
add_table(
    "nn_evolve_params",
    "NNEvolveParams (population.h)",
    "include/autoc/nn/population.h",
    [(f, f"{t} = {d}" if d else t, "nn-evolve") for f, (t, d) in ep_fields.items() if f != "select"],
)

# 8. InavFwRateGains (inav_fw_rate.h)
rate_h = read_text("include/autoc/control/inav_fw_rate.h") or ""
gains_fields = parse_struct_fields(rate_h, "InavFwRateGains")
add_table(
    "inav_fw_rate_gains",
    "InavFwRateGains (inav_fw_rate.h)",
    "include/autoc/control/inav_fw_rate.h",
    [(f, f"{t} = {d}" if d else t, "rate-loop") for f, (t, d) in gains_fields.items()],
)

# 9. CRRCSim hb1_streamer.xml
hb1_vals = parse_hb1_xml(read_text("crrcsim/models/hb1_streamer.xml"))
if hb1_vals:
    add_table(
        "hb1_streamer_xml",
        "hb1_streamer.xml (CRRCSim)",
        "crrcsim/models/hb1_streamer.xml",
        [(k, v, "xml-attr") for k, v in sorted(hb1_vals.items())],
    )

# 10. Bench FC vs Flight FC INAV profile 1
bench_vals = parse_inav_profile1(read_text("xiao/inav-bench.cfg"))
if bench_vals:
    add_table(
        "inav_bench_cfg",
        "xiao/inav-bench.cfg (Bench FC)",
        "xiao/inav-bench.cfg",
        [(k, v, "inav-p1") for k, v in sorted(bench_vals.items())],
    )

hb1_fc_vals = parse_inav_profile1(read_text("xiao/inav-hb1.cfg"))
if hb1_fc_vals:
    add_table(
        "inav_hb1_cfg",
        "xiao/inav-hb1.cfg (Flight FC)",
        "xiao/inav-hb1.cfg",
        [(k, v, "inav-p1") for k, v in sorted(hb1_fc_vals.items())],
    )

# Cross-surface contract relations (keyed on stable anchor parameters)
add_relation("autoc_ini", "autoc_config", ["FitDistScaleBehind"], ["FitDistScaleBehind"])
add_relation("autoc_config", "worker_init", ["FitDistScaleBehind"], ["fitDistScaleBehind"])
add_relation("autoc_config", "cone_constants", ["FitDistScaleBehind"], ["distScaleBehind"])
add_relation("worker_init", "scoring_params", ["fitDistScaleBehind"], ["fitDistScaleBehind"])
add_relation("scoring_params", "scenario_score", ["fitDistScaleBehind"], ["score"])
add_relation("hb1_streamer_xml", "inav_fw_rate_gains", ["roll.maxRate"], ["maxRate"])
add_relation("inav_bench_cfg", "hb1_streamer_xml", ["roll_rate"], ["roll.maxRate"])
add_relation("inav_hb1_cfg", "hb1_streamer_xml", ["roll_rate"], ["roll.maxRate"])

result(schema="database/v0", entities=entities, relationships=relationships)
