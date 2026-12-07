"""Extractor for the "autoc-camera-model" projection (architecture/v0).

Maps the M2 tracker perception pipeline from source target trajectories and
wingtip beacons through airframe obstruction, camera mount/variation,
equidistant sensor grid & circular image-circle clip, composable signal
fidelity layers (PERFECT vs REALISTIC L1-L4), and per-tick perception output.

Deterministic and read-only: reads exclusively from request.root.
"""

import math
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


def find_scalar(text, pattern, default=None):
    if not text:
        return default
    m = re.search(pattern, text)
    return m.group(1).strip() if m else default


def as_float(val, default=None):
    if val is None:
        return default
    try:
        return float(val)
    except ValueError:
        return default


def fmt_num(val, suffix=""):
    if val is None:
        return None
    s = f"{val:g}"
    return f"{s}{suffix}"


def clean_data(d):
    return {k: v for k, v in d.items() if v is not None and v != ""}


ini_text = read_text("autoc-tracker.ini") or ""
ini = parse_ini(ini_text)

cam_h = read_text("include/autoc/eval/camera_config.h") or ""
cam_proj_cc = read_text("src/eval/camera_projection.cc") or ""
beacon_h = read_text("include/autoc/eval/beacon_config.h") or ""
occ_h = read_text("include/autoc/eval/airframe_occlusion.h") or ""
occ_cc = read_text("src/eval/airframe_occlusion.cc") or ""
sig_h = read_text("include/autoc/eval/signal_model.h") or ""
sig_cc = read_text("src/eval/signal_model.cc") or ""
acq_h = read_text("include/autoc/eval/acquisition_state.h") or ""
var_h = read_text("include/autoc/eval/camera_variation.h") or ""
tick_h = read_text("include/autoc/eval/tracker_tick_rule.h") or ""
tick_cc = read_text("src/eval/tracker_tick_rule.cc") or ""
src_loader_h = read_text("include/autoc/eval/source_dmp_loader.h") or ""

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


# 1. Source Trajectory Library & Airspace Seed Split
source_run = ini.get("TrackerSourceRun", "")
source_run_short = source_run
if "/" in source_run:
    run_id, fname = source_run.split("/", 1)
    m = re.search(r"(\d{4}-\d{2}-\d{2}T\d{2}:\d{2})", run_id)
    if m:
        source_run_short = f"{m.group(1)} / {fname}"
source_format = ".srctraj.zst (topology-free)" if source_run.endswith(".srctraj.zst") else ".dmp.zst (EvalResults)"
has_srctraj_hdr = "SourceTrajectoryLibrary" in src_loader_h
seed_mode = "wind-only shared (chase entry/craft/camera independent)" if (
    "subseeds.wind" in ini_text or "wind/airspace ONLY" in ini_text
) else "full shared source seed"
entities["source:trajectory_library"] = {
    "kind": "source",
    "label": "Source Target Library",
    "data": clean_data({
        "format": source_format,
        "topologyIndependentLoader": has_srctraj_hdr,
        "sourceRun": source_run_short,
        "sourceBucket": ini.get("TrackerSourceBucket"),
        "chaseSeedPolicy": seed_mode if ini.get("TrackerChaseUseSourceScenarioSeed") == "1" else "independent chase seed",
    }),
    "evidence": [
        {"kind": "file", "source": "include/autoc/eval/source_dmp_loader.h"},
        {"kind": "file", "source": "autoc-tracker.ini"},
    ],
}

# 2. Target Wingtip Beacons
sep_m = find_scalar(beacon_h, r"kBeaconSeparationM\s*=\s*static_cast<[^>]+>\(([^)]+)\)")
wl_l = ini.get("BeaconLeftWavelengthNm")
wl_r = ini.get("BeaconRightWavelengthNm")
em_flat = ini.get("BeaconEmissionFlatDeg") or find_scalar(sig_cc, r"emission_flat_deg\s*=\s*static_cast<[^>]+>\(([^)]+)\)")
em_half = ini.get("BeaconEmissionHalfPowerDeg") or find_scalar(sig_cc, r"emission_half_power_deg\s*=\s*static_cast<[^>]+>\(([^)]+)\)")
entities["target:wingtip_beacons"] = {
    "kind": "emitter",
    "label": "Target Wingtip Beacons",
    "data": clean_data({
        "separation": f"{sep_m} m (±{ini.get('BeaconRightMountY', '+0.386').lstrip('+')} m)" if sep_m else None,
        "wavelengths": f"{wl_l} nm (L) / {wl_r} nm (R)" if wl_l and wl_r else None,
        "enclosure": "5-face cube-minus-base (outboard, fore, aft, up, down)",
        "emissionProfile": f"flat <= {em_flat} deg, half-power {em_half} deg" if em_flat and em_half else None,
    }),
    "evidence": [
        {"kind": "file", "source": "include/autoc/eval/beacon_config.h"},
        {"kind": "file", "source": "autoc-tracker.ini"},
    ],
}

# 3. Chase Camera Mount & Attitude Frame
mx = ini.get("CameraMountOffsetX") or find_scalar(cam_h, r"kCameraMountOffsetX\s*=\s*static_cast<[^>]+>\(([^)]+)\)")
my = ini.get("CameraMountOffsetY") or find_scalar(cam_h, r"kCameraMountOffsetY\s*=\s*static_cast<[^>]+>\(([^)]+)\)")
mz = ini.get("CameraMountOffsetZ") or find_scalar(cam_h, r"kCameraMountOffsetZ\s*=\s*static_cast<[^>]+>\(([^)]+)\)")
uses_true_attitude = "chase_true_orientation" in tick_h
entities["mount:camera_mount"] = {
    "kind": "geometry",
    "label": "Wing Leading-Edge Mount",
    "data": clean_data({
        "mountBodyNED": f"({mx}, {my}, {mz}) m" if mx and my and mz else None,
        "projectionAttitude": "true airframe q_true (decoupled from IMU board/compass)" if uses_true_attitude else "chase.getOrientation() (coupled to IMU)",
        "obstructionMountSplit": "separate obstruction_mount_offset (translation affects prop clearance only)",
    }),
    "evidence": [
        {"kind": "file", "source": "include/autoc/eval/camera_config.h"},
        {"kind": "file", "source": "include/autoc/eval/tracker_tick_rule.h"},
    ],
}

# 4. Per-Scenario Camera Variation Envelope
cam_var_en = ini.get("EnableCameraVariations") == "1"
bore_sig = as_float(ini.get("CameraBoresightSigmaDeg"))
roll_sig = as_float(ini.get("CameraRollSigmaDeg"))
tx = as_float(ini.get("CameraMountTranslationSigmaX"))
ty = as_float(ini.get("CameraMountTranslationSigmaY"))
tz = as_float(ini.get("CameraMountTranslationSigmaZ"))
entities["variation:camera_variation"] = {
    "kind": "variation",
    "label": "Camera Build Variations (US6)",
    "data": clean_data({
        "enabled": cam_var_en,
        "ramped": "no (full magnitude from gen 0)",
        "boresight2p5Sigma": f"sigma {bore_sig:g} deg (2.5s = +/-{2.5 * bore_sig:g} deg)" if bore_sig is not None else None,
        "roll2p5Sigma": f"sigma {roll_sig:g} deg (2.5s = +/-{2.5 * roll_sig:g} deg)" if roll_sig is not None else None,
        "translation2p5SigmaMm": (
            f"x +/-{2500*tx:g} mm, y +/-{2500*ty:g} mm, z +/-{2500*tz:g} mm"
            if tx is not None and ty is not None and tz is not None else None
        ),
        "wingThicknessSigma": f"{ini.get('CameraWingThicknessSigmaM')} m" if ini.get("CameraWingThicknessSigmaM") else None,
        "ambientSigmaFrac": ini.get("CameraAmbientSigmaFrac"),
    }),
    "evidence": [
        {"kind": "file", "source": "include/autoc/eval/camera_variation.h"},
        {"kind": "file", "source": "autoc-tracker.ini"},
    ],
}

# 5. Chase Airframe Obstruction
occ_en = ini.get("AirframeObstructionEnabled") == "1"
prop_r = ini.get("AirframePropRadius")
prop_att = ini.get("AirframePropAttenuation")
entities["geometry:airframe_obstruction"] = {
    "kind": "geometry",
    "label": "Airframe Self-Occlusion",
    "data": clean_data({
        "enabled": occ_en,
        "opaquePrimitives": "thin wing slab (x [-0.330,-0.152], y +/-0.381) + pod nose box",
        "propellerDisc": f"r={prop_r} m @ x=0, partial attenuation {prop_att} (non-gating)" if prop_r and prop_att else None,
    }),
    "evidence": [
        {"kind": "file", "source": "include/autoc/eval/airframe_occlusion.h"},
        {"kind": "file", "source": "src/eval/airframe_occlusion.cc"},
    ],
}

# 6. Optics & Equidistant Sensor Grid
px_h = int(as_float(ini.get("CameraPixelsH"), 320))
px_v = int(as_float(ini.get("CameraPixelsV"), 200))
dpp = as_float(ini.get("CameraDegPerPixel"))
if dpp is None:
    dpp = as_float(find_scalar(cam_h, r"deg_per_px\s*=\s*static_cast<[^>]+>\(([^)]+)\)"), 0.304)
max_half = as_float(ini.get("CameraMaxHalfAngleDeg"))
has_circular_clip = "max_half_angle_deg" in cam_h and "maxHalfAngleRad" in cam_proj_cc
fov_h = px_h * dpp
fov_v = px_v * dpp
corner_half = math.hypot(fov_h / 2.0, fov_v / 2.0)
det_range = ini.get("CameraDetectionRangeM")
sep_min_px = ini.get("SeparationMinResolvablePx")
shared_px = ini.get("SharedElementPx")
sep_reach_m = None
if sep_m and sep_min_px and dpp:
    sep_rad = math.radians(float(sep_min_px) * dpp)
    if sep_rad > 0:
        sep_reach_m = float(sep_m) / sep_rad
lens_label = "1.26 mm fisheye (042 Field Session 1)" if abs(dpp - 0.548) < 0.02 else "1.8 mm M12 fisheye (031 bench)"
entities["optics:sensor_grid"] = {
    "kind": "optics",
    "label": "Equidistant Sensor Grid & FOV",
    "data": clean_data({
        "lensProfile": lens_label,
        "projection": "equidistant (f*theta), pixel-quantised",
        "sensorGrid": f"{px_h} x {px_v} px (4x binned OV9281)",
        "angularPitch": f"{dpp:g} deg/px",
        "derivedRectFov": f"{fov_h:.1f} deg H x {fov_v:.1f} deg V (corner {corner_half:.1f} deg)",
        "circularImageClip": (
            f"{max_half:g} deg half-angle ({2*max_half:g} deg circular FOV)"
            if has_circular_clip and max_half is not None
            else ("header default 90 deg" if has_circular_clip else "none (rectangular grid only)")
        ),
        "detectionEnvelope": f"{det_range} m asserted" if det_range else None,
        "separationLimit": (
            f"{sep_min_px} px (~{sep_reach_m:.1f} m range)" if sep_reach_m is not None else None
        ),
        "sharedElementLimit": f"{shared_px} px (CDMA merge)" if shared_px else None,
    }),
    "evidence": [
        {"kind": "file", "source": "include/autoc/eval/camera_config.h"},
        {"kind": "file", "source": "src/eval/camera_projection.cc"},
        {"kind": "file", "source": "autoc-tracker.ini"},
    ],
}

# 7. 046 US3 Signal Fidelity Mode Gate (only emitted when TrackerSignalMode exists in code!)
has_signal_mode = "enum class TrackerSignalMode" in sig_h
if has_signal_mode:
    sig_mode = ini.get("TrackerSignalMode", "UNSET")
    hold_mode = ini.get("SignalHoldMode", "SENTINEL")
    entities["signal:mode_gate"] = {
        "kind": "signal",
        "label": "TrackerSignalMode Gate (046)",
        "data": clean_data({
            "activeMode": sig_mode,
            "supportedModes": "PERFECT | REALISTIC (required, fail-loud)",
            "perfectBehavior": "geometry/FOV/range/obstruction ON; q=9, CEP=0.02, TRACKING",
            "holdMode": hold_mode,
        }),
        "evidence": [
            {"kind": "file", "source": "include/autoc/eval/signal_model.h"},
            {"kind": "file", "source": "autoc-tracker.ini"},
        ],
    }

# 8. Layer 1: Link Budget & SNR / CDMA Quality
l1_active = (
    (ini.get("TrackerSignalMode") == "REALISTIC" and ini.get("SignalLayerSnrQuality") == "1")
    if has_signal_mode else True
)
entities["signal:layer1_snr"] = {
    "kind": "signal",
    "label": "L1 Link Budget & SNR/CDMA",
    "data": clean_data({
        "activeInTrackerIni": l1_active,
        "fluxConstant": f"{ini.get('SignalFluxConstant')} uA*m^2/emitter" if ini.get("SignalFluxConstant") else None,
        "ambientAndNoiseFloor": (
            f"{ini.get('SignalAmbientFloor')} + {ini.get('SignalNoiseFloor')} uA (knee {ini.get('SignalAmbientKnee')} uA)"
            if ini.get("SignalAmbientFloor") else None
        ),
        "cdmaPenalty": f"{ini.get('SignalCdmaPenaltyDb')} dB" if ini.get("SignalCdmaPenaltyDb") else None,
        "qRangeDb": f"{ini.get('SignalQFloorDb')}..{ini.get('SignalQSaturationDb')} dB -> q [0..9]" if ini.get("SignalQSaturationDb") else None,
        "qFixThreshold": ini.get("SignalQFixThreshold"),
    }),
    "evidence": [
        {"kind": "file", "source": "include/autoc/eval/signal_model.h"},
        {"kind": "file", "source": "src/eval/signal_model.cc"},
    ],
}

# 9. Layer 2: Per-Beacon Acquisition FSM
l2_active = (
    (ini.get("TrackerSignalMode") == "REALISTIC" and ini.get("SignalLayerAcquisition") == "1")
    if has_signal_mode else True
)
entities["signal:layer2_acquisition"] = {
    "kind": "signal",
    "label": "L2 Acquisition FSM",
    "data": clean_data({
        "activeInTrackerIni": l2_active,
        "states": "SEARCHING -> ACQUIRING -> TRACKING <-> HOLDING",
        "codeWordMs": f"{ini.get('AcquisitionCodeWordMs')} ms" if ini.get("AcquisitionCodeWordMs") else None,
        "coldAcquireMs": f"{ini.get('AcquisitionColdMs')} ms" if ini.get("AcquisitionColdMs") else None,
        "holdMaxMs": f"{ini.get('AcquisitionHoldMaxMs')} ms" if ini.get("AcquisitionHoldMaxMs") else None,
        "coastWindowMs": f"{ini.get('AcquisitionCoastWindowMs')} ms" if ini.get("AcquisitionCoastWindowMs") else None,
        "cepRegimes": (
            f"confident {ini.get('QualityConfidentCep')} / uncertain-id {ini.get('QualityIdentityUncertainCep')} / tentative {ini.get('QualityTentativeCep')}"
            if ini.get("QualityConfidentCep") else None
        ),
    }),
    "evidence": [
        {"kind": "file", "source": "include/autoc/eval/acquisition_state.h"},
        {"kind": "file", "source": "autoc-tracker.ini"},
    ],
}

# 10. Layer 3: Image-Plane Rate Smear (added in 046)
if "rate_smear" in sig_h:
    l3_active = ini.get("TrackerSignalMode") == "REALISTIC" and ini.get("SignalLayerRateSmear") == "1"
    entities["signal:layer3_rate_smear"] = {
        "kind": "signal",
        "label": "L3 Angular Rate Smear",
        "data": clean_data({
            "activeInTrackerIni": l3_active,
            "rateKnee": f"{ini.get('SignalRateKneeDps', '35.0')} deg/s",
            "rateCutoff": f"{ini.get('SignalRateMaxDps', '60.0')} deg/s",
            "mechanism": "image-plane deg/s linear attenuation to cutoff",
        }),
        "evidence": [
            {"kind": "file", "source": "include/autoc/eval/signal_model.h"},
            {"kind": "file", "source": "src/eval/tracker_tick_rule.cc"},
        ],
    }

# 11. Layer 4: Below-Horizon Backdrop Clutter (added in 046)
if "backdrop_clutter" in sig_h:
    l4_active = ini.get("TrackerSignalMode") == "REALISTIC" and ini.get("SignalLayerBackdropClutter") == "1"
    entities["signal:layer4_clutter"] = {
        "kind": "signal",
        "label": "L4 Backdrop Clutter",
        "data": clean_data({
            "activeInTrackerIni": l4_active,
            "terrainPenalty": f"{ini.get('SignalTerrainPenaltyDb', '8.0')} dB below horizon (0 dB sky)",
            "horizonTest": "world-frame NED ray z > 0",
        }),
        "evidence": [
            {"kind": "file", "source": "include/autoc/eval/signal_model.h"},
            {"kind": "file", "source": "src/eval/tracker_tick_rule.cc"},
        ],
    }

# 12. Per-Tick Perception Rule & Carry State
has_rate_hold = "struct BeaconRateHoldState" in tick_h
entities["perception:tick_rule"] = {
    "kind": "perception",
    "label": "projectPerceptionTick()",
    "data": clean_data({
        "cadence": f"{ini.get('ControlIntervalMsec', '50')} ms (20 Hz analytic advance)",
        "cepGateThreshold": ini.get("CepGateThreshold", "1.25"),
        "attitudeInput": "chase_true_orientation (explicit)" if uses_true_attitude else "chase.getOrientation()",
        "carryState": "AcquisitionState + BeaconRateHoldState" if has_rate_hold else "AcquisitionState only",
        "signalDispatch": "TrackerSignalMode (PERFECT / L1-L4)" if has_signal_mode else "always-on L1+L2",
    }),
    "evidence": [
        {"kind": "file", "source": "include/autoc/eval/tracker_tick_rule.h"},
        {"kind": "file", "source": "src/eval/tracker_tick_rule.cc"},
    ],
}

# 13. M2 Perception Output (TrackerObservationRing & Derived Features)
entities["perception:derived_features"] = {
    "kind": "output",
    "label": "M2 Perception Channels (46 slots)",
    "data": clean_data({
        "perBeacon": "L/R bearing_x, bearing_y (rad), CEP x 6 lags [800..0 ms] = 36",
        "derivedPair": "beacon_pair_span[6] (rad), span_rate (rad/s), target_tilt_{sin,cos} = 9",
        "situationalAwareness": "time_since_seen = tanh(t / 2.0 s) = 1",
        "envelopeEstimator": (
            f"span [{ini.get('EnvelopeSpanLo')}, {ini.get('EnvelopeSpanHi')}] rad, centroid <= {ini.get('EnvelopeCentroidRadius')} rad"
            if ini.get("EnvelopeSpanLo") else None
        ),
    }),
    "evidence": [
        {"kind": "file", "source": "include/autoc/eval/tracker_tick_rule.h"},
        {"kind": "file", "source": "autoc-tracker.ini"},
    ],
}

# --- Directed Pipeline Relationships ---
add_edge("poses_target", "source:trajectory_library", "target:wingtip_beacons")
add_edge("emits_ir", "target:wingtip_beacons", "geometry:airframe_obstruction")
add_edge("perturbs_mount", "variation:camera_variation", "mount:camera_mount")
add_edge("perturbs_wing", "variation:camera_variation", "geometry:airframe_obstruction")
add_edge("positions_ray", "mount:camera_mount", "geometry:airframe_obstruction")
add_edge("positions_frame", "mount:camera_mount", "optics:sensor_grid")
add_edge("gates_and_attenuates", "geometry:airframe_obstruction", "optics:sensor_grid")

if has_signal_mode:
    add_edge("projects_to", "optics:sensor_grid", "signal:mode_gate")
    add_edge("gates_l1", "signal:mode_gate", "signal:layer1_snr")
    add_edge("gates_l2", "signal:mode_gate", "signal:layer2_acquisition")
    add_edge("gates_l3", "signal:mode_gate", "signal:layer3_rate_smear")
    add_edge("gates_l4", "signal:mode_gate", "signal:layer4_clutter")
    add_edge("perfect_bypass", "signal:mode_gate", "perception:tick_rule")
    add_edge("feeds_q", "signal:layer1_snr", "signal:layer2_acquisition")
    add_edge("penalizes_snr", "signal:layer4_clutter", "signal:layer1_snr")
    add_edge("modulates_cep", "signal:layer3_rate_smear", "perception:tick_rule")
    add_edge("modulates_cep", "signal:layer2_acquisition", "perception:tick_rule")
else:
    add_edge("feeds_snr", "optics:sensor_grid", "signal:layer1_snr")
    add_edge("feeds_q", "signal:layer1_snr", "signal:layer2_acquisition")
    add_edge("modulates_cep", "signal:layer2_acquisition", "perception:tick_rule")

add_edge("populates", "perception:tick_rule", "perception:derived_features")

result(schema="architecture/v0", entities=entities, relationships=relationships)
