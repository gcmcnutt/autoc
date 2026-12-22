#!/usr/bin/env bash
# generate_pngs.sh — streamlined per-run evolution & flight-strategy PNG suite.
#
#   scripts/generate_pngs.sh <m1|m2> <logfile> [options]
#
# Options:
#   --out DIR            output dir (default: feature dir specs/<NNN>-*/ from the name, else cwd)
#   --compare NAME:LOG   overlay earlier run(s) on evolution / mode / intercept charts (repeatable)
#   --total-gens N       x-axis span for evolution plots (default 800)
#   --stride N           per-gen sampling stride for dmp-backed evolution plots (default 5)
#   --no-cache           don't read or write incremental caches
#   --allow-s3-fetch     allow AWS S3 GET on local dmp cache miss (default: fail fast on miss)
#
# Output suite — focused on evolution over generations + latest-gen flight strategy:
#   Common (M1 + M2, 6 PNGs):
#     1. evolution_progress.png   (evolution, log-only) — fitness, streak, ctrlEffort, crash %,
#                                                         σ/w_rms, wall-clock, rotRatio, whh_xh_ratio
#     2. control_dynamics.png     (evolution, stride-N) — pitch/roll RMS, 2-3 & 3-5 Hz PIO share,
#                                                         per-axis slew |Δout|, cap % & flips/s
#     3. overshoot_progress.png   (evolution, stride-N) — spiral occupancy, off-track orbits,
#                                                         upwind/downwind ΔThr & stall margin
#     4. tracking_by_path.png     (evolution, stride-N) — per-path score/step, pctInStreak, crashes
#     5. flight_envelope.png      (latest gen snapshot) — G-load + exceedances, load vs v²,
#                                                         control work vs dist, per-axis slew/|out|
#     6. path_wind_snapshot.png   (latest gen snapshot) — score/crashes & streak by wind,
#                                                         path×wind heatmap, 6 per-path error hists
#   M2 additions (+2 PNGs → 8 total):
#     7. mode_progress.png        (evolution, log-only) — FOV, track occupancy, range (med + min..p95),
#                                                         worst blind streak, lock-loss causes & totals
#     8. intercept_analysis.png   (latest gen snapshot) — closest approaches, outTh vs spn0/dspn,
#                                                         sensor fidelity, encounters, hull/near-miss
set -euo pipefail

die() { echo "generate_pngs: $*" >&2; exit 1; }

MODE="${1:-}"; LOG="${2:-}"; shift 2 2>/dev/null || true
[[ "$MODE" == "m1" || "$MODE" == "m2" ]] || die "usage: $0 <m1|m2> <logfile> [options]"
[[ -f "$LOG" ]] || die "logfile not found: $LOG"

OUT_ARG=""; COMPARE=(); TOTAL_GENS=800; STRIDE=5; USE_CACHE=1; ALLOW_S3_FETCH=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --out)            OUT_ARG="$2"; shift 2 ;;
    --compare)        COMPARE+=( --compare "$2" ); shift 2 ;;
    --total-gens)     TOTAL_GENS="$2"; shift 2 ;;
    --stride)         STRIDE="$2"; shift 2 ;;
    --no-cache)       USE_CACHE=0; shift ;;
    --full-summary)   shift ;;  # kept as no-op for CLI back-compat
    --allow-s3-fetch) ALLOW_S3_FETCH=1; shift ;;
    *) die "unknown option: $1" ;;
  esac
done

DMP_S3_ARGS=()
if [[ "$ALLOW_S3_FETCH" == 1 ]]; then
  export AUTOC_ALLOW_S3_FETCH=1
  DMP_S3_ARGS=( --allow-s3-fetch )
  S3_FETCH_DESC="allowed (--allow-s3-fetch)"
else
  case "${AUTOC_ALLOW_S3_FETCH:-}" in
    1|[Tt][Rr][Uu][Ee]|[Yy][Ee][Ss]|[Oo][Nn])
      S3_FETCH_DESC="allowed (AUTOC_ALLOW_S3_FETCH=${AUTOC_ALLOW_S3_FETCH})" ;;
    *)
      S3_FETCH_DESC="disabled (cache-only; pass --allow-s3-fetch or AUTOC_ALLOW_S3_FETCH=1)" ;;
  esac
fi
show_s3_fetches() { grep -E '^\[dmp-cache\] (MISS|DISABLED) -> S3 GET' "$1" >&2 || true; }

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DMP="$REPO/build/dmp-dump"
AN="$REPO/src/analytics"
CACHE_DIR="${GENERATE_PNGS_CACHE:-/tmp/generate_pngs_cache}"
[[ -x "$DMP" ]] || die "dmp-dump not built at $DMP (cmake --build build --target dmp-dump)"
DSIG="$(stat -c '%Y_%s' "$DMP" 2>/dev/null || echo nostat)"

if [[ "$MODE" == "m1" ]]; then BUCKET=autoc-m1; INI="$REPO/autoc.ini";         else
                               BUCKET=autoc-m2; INI="$REPO/autoc-tracker.ini"; fi
[[ -f "$INI" ]] || die "config not found: $INI"

CTRL_MSEC="$(grep -oE 'ControlIntervalMsec[ =:]+[0-9]+' "$LOG" | head -1 | grep -oE '[0-9]+$' || true)"
if [[ ! "$CTRL_MSEC" =~ ^[0-9]+$ ]]; then
  CTRL_MSEC="$(grep -E '^[[:space:]]*ControlIntervalMsec' "$INI" | head -1 | sed -E 's/.*=[[:space:]]*([0-9]+).*/\1/')"
  [[ "$CTRL_MSEC" =~ ^[0-9]+$ ]] || CTRL_MSEC=50
fi
TICK_SEC="$(awk "BEGIN{printf \"%.4f\", $CTRL_MSEC/1000.0}")"

RAMP_STEP="$(grep -oE 'VariationRampStep[ =:]+-?[0-9]+' "$LOG" | head -1 | grep -oE -- '-?[0-9]+$' || true)"
if [[ ! "$RAMP_STEP" =~ ^-?[0-9]+$ ]]; then
  RAMP_STEP="$(grep -E '^[[:space:]]*VariationRampStep' "$INI" | head -1 | sed -E 's/.*=[[:space:]]*(-?[0-9]+).*/\1/' || echo 0)"
fi
[[ "$RAMP_STEP" =~ ^-?[0-9]+$ ]] || RAMP_STEP=0

NAME="$(basename "$LOG" .log)"
RUNID="$(grep -E 'Run ID:' "$LOG" | tail -1 | sed -E 's/.*Run ID:[[:space:]]*//')"
[[ -n "$RUNID" ]] || die "no 'Run ID:' line in $LOG"
GEN="$(grep -E '#NNGen gen=' "$LOG" | tail -1 | grep -oE 'gen=[0-9]+' | cut -d= -f2)"
[[ -n "$GEN" ]] || die "no '#NNGen gen=' line in $LOG"
RUN="s3://$BUCKET/$RUNID/"

if [[ -n "$OUT_ARG" ]]; then OUT="$OUT_ARG"; else
  FNUM="$(echo "$NAME" | grep -oE 'autoc-[0-9]{3}' | grep -oE '[0-9]{3}' || true)"
  OUT="$(ls -d "$REPO"/specs/${FNUM}-*/ 2>/dev/null | head -1 || true)"
  [[ -n "$OUT" ]] || OUT="$PWD"
fi
mkdir -p "$OUT"
[[ "$USE_CACHE" == 1 ]] && mkdir -p "$CACHE_DIR"

echo "generate_pngs: mode=$MODE name=$NAME gen=$GEN bucket=$BUCKET"
echo "  run=$RUN"
echo "  out=$OUT  config=$(basename "$INI")  compare=$(( ${#COMPARE[@]} / 2 ))  tick=${TICK_SEC}s"
echo "  s3 fetch=${S3_FETCH_DESC}"

TMP="$(mktemp -d)"; trap 'rm -rf "$TMP"' EXIT
TICK="$TMP/tick.csv"; META="$TMP/meta.yaml"
SAFE="${RUNID//[:\/]/_}"
P3="$(grep -E '^[[:space:]]*AeroStandardPath3' "$INI" | head -1 | sed -E 's/.*=[[:space:]]*([A-Za-z0-9]+).*/\1/' || true)"

echo "  [dmp] latest-gen per-tick CSV + meta ..."
"$DMP" "$RUN" --csv-only -i "$INI" "${DMP_S3_ARGS[@]}" >"$TICK" 2>"$TMP/tick.err" \
  || { cat "$TMP/tick.err" >&2; die "dmp-dump --csv-only failed"; }
show_s3_fetches "$TMP/tick.err"
"$DMP" "$RUN" --meta-only -i "$INI" "${DMP_S3_ARGS[@]}" >"$META" 2>"$TMP/meta.err" \
  || { cat "$TMP/meta.err" >&2; die "dmp-dump --meta-only failed"; }
show_s3_fetches "$TMP/meta.err"

run() { echo "  [plot] $1"; python3 "$AN/$@"; }

cache_arg() {
  if [[ "$USE_CACHE" == 1 ]]; then
    echo "--cache" "$CACHE_DIR/${SAFE}__dmp${DSIG}_$1"
  fi
}

# --- 1. Evolution progress (log-only) ---
run plot_evolution_progress.py --focus "$NAME:$LOG" --run-name "$NAME" \
    --crash-log "$LOG" --total-gens "$TOTAL_GENS" --tick-sec "$TICK_SEC" "${COMPARE[@]}" \
    --out "$OUT/${NAME}_evolution_progress.png"

# --- 2. Control dynamics & PIO evolution (stride-N cached) ---
CTRLDYN_REF=()
if [[ ${#COMPARE[@]} -ge 2 ]]; then
  REF_CD="$CACHE_DIR/ref__${COMPARE[1]%%:*}_ctrldyn_v1.csv"
  [[ -s "$REF_CD" ]] && CTRLDYN_REF=( --ref "${COMPARE[1]%%:*}:$REF_CD" )
fi
# shellcheck disable=SC2046
run control_dynamics.py --run "$RUN" --gens "1-$GEN" --stride "$STRIDE" -i "$INI" \
    --tick-sec "$TICK_SEC" --label "$NAME" --total-gens "$TOTAL_GENS" \
    $(cache_arg ctrldyn_v1.csv) "${CTRLDYN_REF[@]}" \
    -o "$OUT/${NAME}_control_dynamics.png"

# --- 3. Overshoot spirals & airmass evolution (stride-N cached) ---
OVERSHOOT_REF=()
if [[ ${#COMPARE[@]} -ge 2 ]]; then
  REF_OV="$CACHE_DIR/ref__${COMPARE[1]%%:*}_overshoot_v1.csv"
  [[ -s "$REF_OV" ]] && OVERSHOOT_REF=( --ref "${COMPARE[1]%%:*}:$REF_OV" )
fi
# shellcheck disable=SC2046
run overshoot_progress.py --run "$RUN" --gens "1-$GEN" --stride "$STRIDE" -i "$INI" \
    --tick-sec "$TICK_SEC" --label "$NAME" --total-gens "$TOTAL_GENS" \
    $(cache_arg overshoot_v1.csv) "${OVERSHOOT_REF[@]}" \
    -o "$OUT/${NAME}_overshoot_progress.png"

# --- 4. Per-path tracking evolution (stride-N --meta-only cached) ---
BYPATH_REF=()
if [[ ${#COMPARE[@]} -ge 2 ]]; then
  REF_BP="$CACHE_DIR/ref__${COMPARE[1]%%:*}_bypath_v2.csv"
  [[ -s "$REF_BP" ]] && BYPATH_REF=( --ref "${COMPARE[1]%%:*}:$REF_BP" )
fi
# shellcheck disable=SC2046
run tracking_by_path_progress.py --run "$RUN" --gens "1-$GEN" --stride "$STRIDE" -i "$INI" \
    --label "$NAME" --total-gens "$TOTAL_GENS" --path3 "${P3:-FortyFive}" \
    $(cache_arg bypath_v2.csv) "${BYPATH_REF[@]}" \
    -o "$OUT/${NAME}_tracking_by_path.png"

# --- 5. Flight envelope & control snapshot (latest gen) ---
run flight_envelope.py "$TICK" --label "$NAME" --gen "$GEN" \
    -o "$OUT/${NAME}_flight_envelope.png"

# --- 6. Path × wind & tracking-error snapshot (latest gen) ---
run path_wind_snapshot.py --csv "$TICK" --meta "$META" --label "$NAME" --gen "$GEN" \
    --path3 "${P3:-FortyFive}" -o "$OUT/${NAME}_path_wind_snapshot.png"

# --- M2 additions (+2 PNGs) ---
if [[ "$MODE" == "m2" ]]; then
  # 7. M2 mode competence & lock-loss evolution (log-only)
  MR_ARGS=( --run "$NAME:$LOG" )
  for ((i=1; i<${#COMPARE[@]}; i+=2)); do MR_ARGS+=( --run "${COMPARE[i]}" ); done
  run mode_progress.py "${MR_ARGS[@]}" --tick-sec "$TICK_SEC" \
      --total-gens "$TOTAL_GENS" --variation-ramp "$RAMP_STEP" \
      -o "$OUT/${NAME}_mode_progress.png"

  # 8. Close-in intercept & throttle policy snapshot (latest gen, optional A/B)
  INTERCEPT_CMP=()
  if [[ ${#COMPARE[@]} -ge 2 ]]; then
    CSPEC="${COMPARE[1]}"; CNAME="${CSPEC%%:*}"; CLOG="${CSPEC#*:}"
    CRUNID="$(grep -E 'Run ID:' "$CLOG" 2>/dev/null | tail -1 | sed -E 's/.*Run ID:[[:space:]]*//' || true)"
    if [[ -n "$CRUNID" ]] && "$DMP" "s3://$BUCKET/$CRUNID/" --csv-only --gen "$GEN" -i "$INI" "${DMP_S3_ARGS[@]}" >"$TMP/cmp_tick.csv" 2>"$TMP/cmp.err"; then
      show_s3_fetches "$TMP/cmp.err"
      INTERCEPT_CMP=( --compare "$CNAME:$TMP/cmp_tick.csv" )
    elif [[ -n "$CRUNID" ]] && "$DMP" "s3://$BUCKET/$CRUNID/" --csv-only -i "$INI" "${DMP_S3_ARGS[@]}" >"$TMP/cmp_tick.csv" 2>"$TMP/cmp2.err"; then
      show_s3_fetches "$TMP/cmp2.err"
      INTERCEPT_CMP=( --compare "${CNAME}-final:$TMP/cmp_tick.csv" )
    fi
  fi
  run intercept_analysis.py --csv "$TICK" --label "$NAME" --gen "$GEN" \
      --tick-sec "$TICK_SEC" "${INTERCEPT_CMP[@]}" -o "$OUT/${NAME}_intercept_analysis.png"
fi

echo "generate_pngs: done — wrote to $OUT:"
ls -1 "$OUT/${NAME}"_*.png | sed 's/^/  /'
