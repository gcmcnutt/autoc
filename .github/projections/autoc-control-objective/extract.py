"""Extractor for the "autoc-control-objective" projection.

Maps the end-to-end autoc + crrcsim + xiao control-interface, scoring-surface,
RPC wire-contract, selection, and evolution architecture directly from repository
sources, configs, XML, and INAV profiles.

Deterministic and read-only: reads files under request.root, with deterministic
git-submodule fallback for crrcsim/ when Projections checks out a historical
commit into a worktree where submodules are uninitialized.
"""

import os
import re
import subprocess
import sys
import xml.etree.ElementTree as ET

from projections import request, result


ROOT = request.root
REPO = request.get("repository", {})
CHECKOUT = REPO.get("checkout") or ROOT
MODE = REPO.get("mode", "in-place")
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
        # Format: "160000 commit <sha>\tcrrcsim"
        parts = out.split()
        if len(parts) >= 3 and parts[1] == "commit":
            _SUBMODULE_SHA_CACHE = parts[2]
            return _SUBMODULE_SHA_CACHE
    except Exception:
        pass
    _SUBMODULE_SHA_CACHE = ""
    return _SUBMODULE_SHA_CACHE


def read_text(relpath):
    """Read a file from the examined revision (including crrcsim submodule)."""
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
        if not line or line.startswith("#") or line.startswith(";") or line.startswith("["):
            continue
        if "=" not in line:
            continue
        k, v = line.split("=", 1)
        k = k.strip()
        if k not in wanted:
            continue
        # Strip inline comments
        for sep in ("#", ";"):
            if sep in v:
                v = v.split(sep, 1)[0]
        out[k] = v.strip()
    return out


def parse_inav_profile1(text):
    """Parse INAV CLI dump control_profile 1 rate/expo keys."""
    out = {}
    if not text:
        return out
    in_p1 = False
    target_keys = {
        "rc_expo",
        "rc_yaw_expo",
        "roll_rate",
        "pitch_rate",
        "manual_rc_expo",
        "manual_roll_rate",
        "manual_pitch_rate",
    }
    for raw in text.splitlines():
        line = raw.strip()
        if line == "control_profile 1":
            in_p1 = True
            continue
        if in_p1 and re.match(r"^(?:control_profile|mixer_profile|battery_profile)\s+\d+$", line):
            break
        if in_p1 and line.startswith("set "):
            m = re.match(r"^set\s+(\w+)\s*=\s*(.+)$", line)
            if m and m.group(1) in target_keys:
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
        for attr in ("commandScale", "rcExpo", "maxRate", "kP", "kI", "kD", "kFF", "itermLockRateThresholdPct"):
            if attr in el.attrib:
                out[f"{axis}.{attr}"] = el.attrib[attr]
    return out


def parse_struct_fields(text, struct_name):
    """Extract simple member declarations inside `struct <name> { ... };`."""
    if not text:
        return {}
    m = re.search(rf"\bstruct\s+{re.escape(struct_name)}\s*\{{(.*?)\n\}};", text, re.S)
    if not m:
        return {}
    body = m.group(1)
    fields = {}
    for raw in body.splitlines():
        line = raw.split("//", 1)[0].strip()
        if not line or line.startswith(("static ", "template", "void ", "inline ", "int m =", "}", "if", "return", "ar(", "mode")):
            continue
        if "(" in line or "{" in line or line.endswith(":"):
            continue
        fm = re.match(r"^([\w:<>]+(?:\s+[\w:<>]+)?)\s+(\w+)(?:\s*=\s*([^;]+))?\s*;$", line)
        if fm:
            ftype, fname, fdef = fm.group(1).strip(), fm.group(2).strip(), (fm.group(3) or "").strip()
            fields[fname] = f"{ftype} = {fdef}" if fdef else ftype
    return fields


def parse_serialize_fields(text, struct_name):
    """Extract ordered field names passed to `ar(...)` inside a struct's serialize()."""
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
    """Extract X(type, field, "Key") entries and their struct defaults from config.h."""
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
            default_val = defaults.get(field, "")
            out[key] = f"{ftype} = {default_val}" if default_val else ftype
    return out


INI_FOCUS_KEYS = [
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


# --- Layer 1: Config & Hardware Surfaces ---
autoc_ini = read_text("autoc.ini")
if autoc_ini is not None:
    entities["config:autoc.ini"] = {
        "kind": "config",
        "label": "autoc.ini (Training)",
        "data": parse_ini(autoc_ini, INI_FOCUS_KEYS),
        "evidence": [{"kind": "file", "source": "autoc.ini"}],
    }

autoc_eval_ini = read_text("autoc-eval.ini")
if autoc_eval_ini is not None:
    entities["config:autoc-eval.ini"] = {
        "kind": "config",
        "label": "autoc-eval.ini (Eval)",
        "data": parse_ini(autoc_eval_ini, INI_FOCUS_KEYS),
        "evidence": [{"kind": "file", "source": "autoc-eval.ini"}],
    }

hb1_xml = read_text("crrcsim/models/hb1_streamer.xml")
if hb1_xml is not None:
    entities["config:hb1_streamer.xml"] = {
        "kind": "config",
        "label": "hb1_streamer.xml (CRRCSim)",
        "data": parse_hb1_xml(hb1_xml),
        "evidence": [{"kind": "file", "source": "crrcsim/models/hb1_streamer.xml"}],
    }

inav_bench = read_text("xiao/inav-bench.cfg")
if inav_bench is not None:
    entities["config:inav-bench.cfg"] = {
        "kind": "config",
        "label": "inav-bench.cfg (Bench FC)",
        "data": parse_inav_profile1(inav_bench),
        "evidence": [{"kind": "file", "source": "xiao/inav-bench.cfg"}],
    }

inav_hb1 = read_text("xiao/inav-hb1.cfg")
if inav_hb1 is not None:
    entities["config:inav-hb1.cfg"] = {
        "kind": "config",
        "label": "inav-hb1.cfg (Flight FC)",
        "data": parse_inav_profile1(inav_hb1),
        "evidence": [{"kind": "file", "source": "xiao/inav-hb1.cfg"}],
    }


# --- Layer 2: Control Interface & Sim/Firmware Execution ---
inav_rate_h = read_text("include/autoc/control/inav_fw_rate.h") or ""
gains_fields = parse_struct_fields(inav_rate_h, "InavFwRateGains")
has_apply_expo = "applyInavRcExpo(" in inav_rate_h
entities["control:inav_fw_rate"] = {
    "kind": "control",
    "label": "InavFwRate (Shared Loop)",
    "data": {
        "gainsRcExpo": gains_fields.get("rcExpo", "absent"),
        "stickShaping": "applyInavRcExpo" if has_apply_expo else "linear",
    },
    "evidence": [{"kind": "file", "source": "include/autoc/control/inav_fw_rate.h"}],
}

if has_apply_expo:
    entities["control:apply_inav_rc_expo"] = {
        "kind": "control",
        "label": "applyInavRcExpo()",
        "data": {
            "formula": "x * ((1 - e) + e * x^2)",
            "domain": "cmd in [-1,1], rcExpo in [0,100]",
        },
        "evidence": [{"kind": "file", "source": "include/autoc/control/inav_fw_rate.h"}],
    }

cntrl_cpp = read_text("crrcsim/src/mod_cntrl/cntrl_inavfwrate/cntrl_inavfwrate.cpp") or ""
cntrl_h = read_text("crrcsim/src/mod_cntrl/cntrl_inavfwrate/cntrl_inavfwrate.h") or ""
entities["control:cntrl_inavfwrate"] = {
    "kind": "control",
    "label": "CRRCSim Cntrl_InavFwRate",
    "data": {
        "readsXmlRcExpo": 'getDouble("rcExpo")' in cntrl_cpp,
        "validatesRcExpoBounds": "out of valid INAV range [0, 100]" in cntrl_cpp,
        "exposesRcExpoGetters": "rollRcExpo()" in cntrl_h and "pitchRcExpo()" in cntrl_h,
    },
    "evidence": [
        {"kind": "file", "source": "crrcsim/src/mod_cntrl/cntrl_inavfwrate/cntrl_inavfwrate.cpp"},
        {"kind": "file", "source": "crrcsim/src/mod_cntrl/cntrl_inavfwrate/cntrl_inavfwrate.h"},
    ],
}

inputdev_cpp = read_text("crrcsim/src/mod_inputdev/inputdev_autoc/inputdev_autoc.cpp") or ""
entities["control:inputdev_autoc"] = {
    "kind": "control",
    "label": "CRRCSim T_TX_InterfaceAUTOC",
    "data": {
        "pidLogAppliesRcExpo": "applyInavRcExpo(" in inputdev_cpp,
        "passesFlatTopTubeParams": "init_.fitCoreRadius" in inputdev_cpp,
        "envelopeUsesLeakyDecay": "init_.fitStreakDecayRatio" in inputdev_cpp,
    },
    "evidence": [{"kind": "file", "source": "crrcsim/src/mod_inputdev/inputdev_autoc/inputdev_autoc.cpp"}],
}

tracker_helper_cpp = read_text("crrcsim/src/mod_inputdev/inputdev_autoc/crrcsim_tracker_helper.cpp") or ""
entities["control:tracker_helper"] = {
    "kind": "control",
    "label": "CRRCSim TrackerHelper",
    "data": {
        "envelopeUsesLeakyDecay": "init.fitStreakDecayRatio" in tracker_helper_cpp,
    },
    "evidence": [{"kind": "file", "source": "crrcsim/src/mod_inputdev/inputdev_autoc/crrcsim_tracker_helper.cpp"}],
}

msplink_cpp = read_text("xiao/src/msplink.cpp") or ""
entities["control:xiao_msplink"] = {
    "kind": "control",
    "label": "Xiao msplink (Flight)",
    "data": {
        "passesFlatTopTubeParams": "cone.coreRadius" in msplink_cpp,
        "envelopeUsesLeakyDecay": "cone.streakDecayRatio" in msplink_cpp,
    },
    "evidence": [{"kind": "file", "source": "xiao/src/msplink.cpp"}],
}

nn2cpp_cc = read_text("tools/nn2cpp.cc") or ""
entities["control:nn2cpp"] = {
    "kind": "control",
    "label": "tools/nn2cpp (Codegen)",
    "data": {
        "bakesTubeGeometry": "fitCoreRadius" in nn2cpp_cc and "fitApexOffset" in nn2cpp_cc,
        "bakesStreakDecayRatio": "fitStreakDecayRatio" in nn2cpp_cc,
    },
    "evidence": [{"kind": "file", "source": "tools/nn2cpp.cc"}],
}


# --- Layer 3: Objective & Scoring Surface ---
cone_h = read_text("include/autoc/eval/cone_constants.h") or ""
cone_fields = parse_struct_fields(cone_h, "ConeConstants")
entities["objective:cone_constants"] = {
    "kind": "objective",
    "label": "ConeConstants (Shared)",
    "data": cone_fields,
    "evidence": [{"kind": "file", "source": "include/autoc/eval/cone_constants.h"}],
}

env_h = read_text("include/autoc/eval/envelope_state.h") or ""
env_leaky = "streak_decay_ratio" in env_h
entities["objective:envelope_state"] = {
    "kind": "objective",
    "label": "EnvelopeState",
    "data": {
        "streakBehavior": "asymmetric_leaky_decay" if env_leaky else "hard_reset_on_exit",
        "defaultDecayRatio": "4.0" if "kDefaultStreakDecayRatio" in env_h else "reset_to_0",
    },
    "evidence": [{"kind": "file", "source": "include/autoc/eval/envelope_state.h"}],
}

fc_h = read_text("include/autoc/eval/fitness_computer.h") or ""
fc_cc = read_text("src/eval/fitness_computer.cc") or ""
flat_top = "coreRadius_" in fc_h and "apexOffset_" in fc_h
leaky_fc = "streakDecayRatio_" in fc_h
entities["objective:fitness_computer"] = {
    "kind": "objective",
    "label": "FitnessComputer",
    "data": {
        "surfaceShape": "flat_top_tube_offset_apex" if flat_top else "conical_v4",
        "gradientSingularity": "bounded_1_over_apexOffset" if flat_top else "unbounded_1_over_d",
        "streakMode": "asymmetric_leaky_double" if leaky_fc else "hard_reset_int",
    },
    "evidence": [
        {"kind": "file", "source": "include/autoc/eval/fitness_computer.h"},
        {"kind": "file", "source": "src/eval/fitness_computer.cc"},
    ],
}

fd_h = read_text("include/autoc/eval/fitness_decomposition.h") or ""
fd_cc = read_text("src/eval/fitness_decomposition.cc") or ""
has_ctrl_effort = "controlEffortStep(" in fd_h
scoring_fields = parse_struct_fields(fd_h, "ScoringParams")
entities["objective:fitness_decomposition"] = {
    "kind": "objective",
    "label": "computeSingleScenarioScore",
    "data": {
        "fitDistScaleAheadDefault": scoring_fields.get("fitDistScaleAhead", ""),
        "computesControlEffort": "control_effort" in fd_cc,
        "crashPadsEnergyScore": "remaining_ticks" in fd_cc and "energy_score" in fd_cc,
        "handlesEmptyTicksCrash": "if (path.empty())" in fd_cc and "ticks.empty()" not in fd_cc.split("if (path.empty())")[0][-40:],
    },
    "evidence": [
        {"kind": "file", "source": "include/autoc/eval/fitness_decomposition.h"},
        {"kind": "file", "source": "src/eval/fitness_decomposition.cc"},
    ],
}

if has_ctrl_effort:
    entities["objective:control_effort"] = {
        "kind": "objective",
        "label": "controlEffortStep() [Composite]",
        "data": {
            "formula": "(u_pt^2 + u_rl^2) + tau_s^2 * (du_pt^2 + du_rl^2 + du_th^2)",
            "crashPadPerTick": "2 + 12 * tau_s^2",
        },
        "evidence": [{"kind": "file", "source": "include/autoc/eval/fitness_decomposition.h"}],
    }


# --- Layer 4: Config & RPC Wire Contracts ---
config_h = read_text("include/autoc/util/config.h") or ""
entities["contract:autoc_config"] = {
    "kind": "contract",
    "label": "AutocConfig (X-Macro)",
    "data": parse_xmacro_config(config_h, INI_FOCUS_KEYS),
    "evidence": [{"kind": "file", "source": "include/autoc/util/config.h"}],
}

if "phase0dConfigValid(" in config_h:
    entities["contract:phase0d_config_validator"] = {
        "kind": "contract",
        "label": "phase0dConfigValid()",
        "data": {
            "checks": "apexOffset>0, tube>=0, decay>=0, tau>=0, elitismBand in [0,1), weightDecay in [0,1)",
        },
        "evidence": [
            {"kind": "file", "source": "include/autoc/util/config.h"},
            {"kind": "file", "source": "src/util/config.cc"},
        ],
    }

proto_h = read_text("include/autoc/rpc/protocol.h") or ""
wi_wire = parse_serialize_fields(proto_h, "WorkerInit")
ss_wire = parse_serialize_fields(proto_h, "ScenarioScore")
wi_focus = [
    "fitDistScaleBehind", "fitDistScaleAhead", "fitConeAngleDeg",
    "fitCoreRadius", "fitApexOffset", "fitCoreAhead", "fitCoreAngleDeg",
    "fitStreakThreshold", "fitStreakRampSec", "fitStreakMultiplierMax",
    "fitStreakDecayRatio", "controlEffortSlewTau",
]
entities["contract:worker_init"] = {
    "kind": "contract",
    "label": "RPC WorkerInit",
    "data": {k: ("serialized" if k in wi_wire else "absent") for k in wi_focus if k in wi_wire},
    "evidence": [{"kind": "file", "source": "include/autoc/rpc/protocol.h"}],
}

ss_focus = ["score", "stability_score", "energy_score", "control_effort", "excess_rotation", "prediction_score"]
entities["contract:scenario_score"] = {
    "kind": "contract",
    "label": "RPC ScenarioScore",
    "data": {k: "serialized" for k in ss_focus if k in ss_wire},
    "evidence": [{"kind": "file", "source": "include/autoc/rpc/protocol.h"}],
}


# --- Layer 5: Selection & Evolution ---
sel_h = read_text("include/autoc/eval/selection.h") or ""
sel_cc = read_text("src/eval/selection.cc") or ""
has_excess_enum = "enum class ExcessRotationAxisMode" in sel_h
has_effort_tb = "control_effort_tiebreak" in sel_h
entities["evolution:lexicase_select"] = {
    "kind": "evolution",
    "label": "lexicase_select()",
    "data": {
        "scoreTiebreak": "ScenarioScore::control_effort" if has_effort_tb else "ScenarioScore::excess_rotation",
        "independentExcessAxis": "rot_independent" in sel_cc,
        "standaloneEnergyAxis": "&ScenarioScore::energy_score" in sel_cc,
    },
    "evidence": [
        {"kind": "file", "source": "include/autoc/eval/selection.h"},
        {"kind": "file", "source": "src/eval/selection.cc"},
    ],
}

if has_excess_enum:
    entities["evolution:excess_rotation_axis_mode"] = {
        "kind": "evolution",
        "label": "ExcessRotationAxisMode",
        "data": {
            "modes": "Off | Independent | Conditional",
        },
        "evidence": [{"kind": "file", "source": "include/autoc/eval/selection.h"}],
    }

pop_h = read_text("include/autoc/nn/population.h") or ""
pop_cc = read_text("src/nn/population.cc") or ""
has_rank_elites = "nn_rank_elites(" in pop_h
has_weight_rms = "nn_weight_rms(" in pop_h
has_weight_decay = "weight_decay" in pop_h
entities["evolution:nn_population"] = {
    "kind": "evolution",
    "label": "NNPopulation Evolution",
    "data": {
        "mutationWeightDecay": has_weight_decay,
        "eliteSelection": "lexicographic_band_control_effort" if has_rank_elites else "pure_fitness_sort",
        "elitismBandParam": "elitism_band" in pop_h,
    },
    "evidence": [
        {"kind": "file", "source": "include/autoc/nn/population.h"},
        {"kind": "file", "source": "src/nn/population.cc"},
    ],
}

if has_rank_elites:
    entities["evolution:nn_rank_elites"] = {
        "kind": "evolution",
        "label": "nn_rank_elites() [Calm Elite]",
        "data": {
            "policy": "zero-crash tier -> score band -> min control_effort",
        },
        "evidence": [
            {"kind": "file", "source": "include/autoc/nn/population.h"},
            {"kind": "file", "source": "src/nn/population.cc"},
        ],
    }

if has_weight_rms:
    entities["evolution:nn_weight_rms"] = {
        "kind": "evolution",
        "label": "nn_weight_rms() [#NNGen]",
        "data": {
            "telemetry": "w_rms logged per generation",
        },
        "evidence": [
            {"kind": "file", "source": "include/autoc/nn/population.h"},
            {"kind": "file", "source": "src/nn/population.cc"},
        ],
    }

autoc_cc = read_text("src/autoc.cc") or ""
entities["evolution:autoc_trainer"] = {
    "kind": "evolution",
    "label": "autoc Trainer Loop",
    "data": {
        "validatesPhase0dConfig": "phase0dConfigValid(" in autoc_cc,
        "wiresControlEffortTiebreak": "controlEffortTiebreak" in autoc_cc,
        "wiresLexicographicElitism": "lexicographicElitismBand" in autoc_cc,
        "wiresWeightDecay": "nnWeightDecay" in autoc_cc,
        "logsWeightRms": "w_rms=" in autoc_cc,
    },
    "evidence": [{"kind": "file", "source": "src/autoc.cc"}],
}


# --- Directed Relationships (system data & control flow) ---
add_edge("configures", "config:autoc.ini", "contract:autoc_config")
add_edge("configures", "config:autoc-eval.ini", "contract:autoc_config")
add_edge("validates", "contract:phase0d_config_validator", "contract:autoc_config")
add_edge("serializes_to", "contract:autoc_config", "contract:worker_init")
add_edge("configures", "contract:autoc_config", "evolution:autoc_trainer")
add_edge("configures", "contract:autoc_config", "control:nn2cpp")

add_edge("parity_bench", "config:inav-bench.cfg", "config:hb1_streamer.xml")
add_edge("parity_flight", "config:inav-hb1.cfg", "config:hb1_streamer.xml")
add_edge("configures", "config:hb1_streamer.xml", "control:cntrl_inavfwrate")
add_edge("calls", "control:cntrl_inavfwrate", "control:inav_fw_rate")
add_edge("shapes_stick", "control:inav_fw_rate", "control:apply_inav_rc_expo")
add_edge("logs_rate_cmd", "control:inputdev_autoc", "control:apply_inav_rc_expo")
add_edge("queries_gains", "control:inputdev_autoc", "control:cntrl_inavfwrate")

add_edge("initializes", "contract:worker_init", "control:inputdev_autoc")
add_edge("initializes", "contract:worker_init", "objective:fitness_decomposition")
add_edge("scores_tick", "control:inputdev_autoc", "objective:fitness_computer")
add_edge("advances_streak", "control:inputdev_autoc", "objective:envelope_state")
add_edge("advances_streak", "control:tracker_helper", "objective:envelope_state")

add_edge("bakes", "control:nn2cpp", "objective:cone_constants")
add_edge("drives_flight", "objective:cone_constants", "control:xiao_msplink")
add_edge("scores_tick", "control:xiao_msplink", "objective:fitness_computer")
add_edge("advances_streak", "control:xiao_msplink", "objective:envelope_state")

add_edge("evaluates", "objective:fitness_decomposition", "objective:fitness_computer")
add_edge("computes", "objective:fitness_decomposition", "objective:control_effort")
add_edge("produces", "objective:fitness_decomposition", "contract:scenario_score")

add_edge("feeds", "contract:scenario_score", "evolution:lexicase_select")
add_edge("ranks", "contract:scenario_score", "evolution:nn_rank_elites")
add_edge("configures", "evolution:excess_rotation_axis_mode", "evolution:lexicase_select")
add_edge("selects_parents", "evolution:autoc_trainer", "evolution:lexicase_select")
add_edge("evolves", "evolution:autoc_trainer", "evolution:nn_population")
add_edge("selects_elites", "evolution:nn_population", "evolution:nn_rank_elites")
add_edge("logs_telemetry", "evolution:autoc_trainer", "evolution:nn_weight_rms")

result(schema="architecture/v0", entities=entities, relationships=relationships)
