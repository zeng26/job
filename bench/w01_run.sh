#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
BUILD_DIR="${BUILD_DIR:-${REPO_ROOT}/build}"
PYTHON_BIN="${PYTHON_BIN:-/usr/bin/python3}"
CAP_BIN="${BUILD_DIR}/capture/w01_capture"

PROFILE="smoke"
DEV="/dev/video0"
FMT="MJPG"
WIDTH=640
HEIGHT=480
FPS=30
BUFS=4
DURATION=""
MAX_FRAMES=0
MIN_FRAMES=""
QUEUE_CAP=8
SAVE_EVERY=""
CONSUMER_DELAY_MS=""
INLINE_DELAY_MS=""
MAX_TIMEOUTS=6
MIN_VALID_RATIO="0.95"
FORCE_S_FMT=0
SOURCE="cam0"
RUN_ID=""

usage() {
  cat <<EOF
Usage: bash bench/w01_run.sh [options]
  --profile <smoke|baseline10m|slow-consumer|inline-stall|custom>
  --dev <path>              (default /dev/video0)
  --fmt <MJPG|YUYV>         (default MJPG)
  --width <N>               (default 640)
  --height <N>              (default 480)
  --fps <N>                 (default 30)
  --bufs <N>                (default 4)
  --duration <sec>          Override profile duration
  --max-frames <N>          Stop after N frames (0=unlimited)
  --min-frames <N>          Minimum frames for exit 0
  --queue-cap <N>           Bounded consumer queue capacity (default 8)
  --save-every <N>          Save every Nth frame to .mjpgpack (0=disable)
  --consumer-delay-ms <N>   Delay in consumer thread (ms)
  --inline-delay-ms <N>     Delay in capture thread before QBUF (ms)
  --max-timeouts <N>        Consecutive poll timeouts before fatal exit 3
  --min-valid-ratio <R>     Analyzer valid decoded ratio threshold (default 0.95)
  --force-s-fmt             Always call VIDIOC_S_FMT
  --source <label>          CSV source label (default cam0)
  --run-id <id>             Override run directory name
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --profile) PROFILE="$2"; shift 2 ;;
    --dev) DEV="$2"; shift 2 ;;
    --fmt) FMT="$2"; shift 2 ;;
    --width) WIDTH="$2"; shift 2 ;;
    --height) HEIGHT="$2"; shift 2 ;;
    --fps) FPS="$2"; shift 2 ;;
    --bufs) BUFS="$2"; shift 2 ;;
    --duration) DURATION="$2"; shift 2 ;;
    --max-frames) MAX_FRAMES="$2"; shift 2 ;;
    --min-frames) MIN_FRAMES="$2"; shift 2 ;;
    --queue-cap) QUEUE_CAP="$2"; shift 2 ;;
    --save-every) SAVE_EVERY="$2"; shift 2 ;;
    --consumer-delay-ms) CONSUMER_DELAY_MS="$2"; shift 2 ;;
    --inline-delay-ms) INLINE_DELAY_MS="$2"; shift 2 ;;
    --max-timeouts) MAX_TIMEOUTS="$2"; shift 2 ;;
    --min-valid-ratio) MIN_VALID_RATIO="$2"; shift 2 ;;
    --force-s-fmt) FORCE_S_FMT=1; shift ;;
    --source) SOURCE="$2"; shift 2 ;;
    --run-id) RUN_ID="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "[ERROR] Unknown option: $1" >&2; usage; exit 2 ;;
  esac
done

case "${PROFILE}" in
  smoke)
    : "${DURATION:=10}"
    : "${MIN_FRAMES:=30}"
    : "${SAVE_EVERY:=1}"
    : "${CONSUMER_DELAY_MS:=0}"
    : "${INLINE_DELAY_MS:=0}"
    ;;
  baseline10m)
    : "${DURATION:=600}"
    : "${MIN_FRAMES:=1000}"
    : "${SAVE_EVERY:=1}"
    : "${CONSUMER_DELAY_MS:=0}"
    : "${INLINE_DELAY_MS:=0}"
    ;;
  slow-consumer)
    : "${DURATION:=60}"
    : "${MIN_FRAMES:=100}"
    : "${SAVE_EVERY:=10}"
    : "${CONSUMER_DELAY_MS:=50}"
    : "${INLINE_DELAY_MS:=0}"
    ;;
  inline-stall)
    : "${DURATION:=60}"
    : "${MIN_FRAMES:=100}"
    : "${SAVE_EVERY:=10}"
    : "${CONSUMER_DELAY_MS:=0}"
    : "${INLINE_DELAY_MS:=50}"
    ;;
  custom)
    : "${DURATION:=10}"
    : "${MIN_FRAMES:=1}"
    : "${SAVE_EVERY:=1}"
    : "${CONSUMER_DELAY_MS:=0}"
    : "${INLINE_DELAY_MS:=0}"
    ;;
  *)
    echo "[ERROR] Unknown profile: ${PROFILE}" >&2
    exit 2
    ;;
esac

if [[ ! -x "${CAP_BIN}" ]]; then
  echo "[BUILD] Compiling w01_capture into ${BUILD_DIR}..."
  cmake -S "${REPO_ROOT}" -B "${BUILD_DIR}" -DCMAKE_BUILD_TYPE=Release
  cmake --build "${BUILD_DIR}" -j
fi

if [[ ! -x "${PYTHON_BIN}" ]]; then
  echo "[ERROR] PYTHON_BIN not executable: ${PYTHON_BIN}" >&2
  exit 2
fi

TS="$(date +%Y%m%d_%H%M%S)"
if [[ -z "${RUN_ID}" ]]; then
  RUN_ID="w01_${PROFILE}_${TS}"
fi
OUT_DIR="${REPO_ROOT}/data/runs/${RUN_ID}"
mkdir -p "${OUT_DIR}/analysis"

CSV_OUT="${OUT_DIR}/frames.csv"
PACK_OUT="${OUT_DIR}/frames.mjpgpack"
CAP_JSON="${OUT_DIR}/capture_summary.json"
MANIFEST="${OUT_DIR}/run_manifest.json"
GIT_COMMIT="$(git -C "${REPO_ROOT}" rev-parse --short HEAD 2>/dev/null || echo 'no-git')"
START_ISO="$(date -Iseconds)"

CMD=(
  "${CAP_BIN}"
  --dev "${DEV}"
  --run-id "${RUN_ID}"
  --source "${SOURCE}"
  --fmt "${FMT}"
  --width "${WIDTH}"
  --height "${HEIGHT}"
  --fps "${FPS}"
  --bufs "${BUFS}"
  --duration "${DURATION}"
  --max-frames "${MAX_FRAMES}"
  --min-frames "${MIN_FRAMES}"
  --queue-cap "${QUEUE_CAP}"
  --save-every "${SAVE_EVERY}"
  --consumer-delay-ms "${CONSUMER_DELAY_MS}"
  --inline-delay-ms "${INLINE_DELAY_MS}"
  --max-timeouts "${MAX_TIMEOUTS}"
  --csv-out "${CSV_OUT}"
  --summary-json "${CAP_JSON}"
)
if [[ "${SAVE_EVERY}" -gt 0 ]]; then
  CMD+=(--pack-out "${PACK_OUT}")
fi
if [[ "${FORCE_S_FMT}" -eq 1 ]]; then
  CMD+=(--force-s-fmt)
fi

echo "[RUN] ${RUN_ID} (profile=${PROFILE}, dev=${DEV}, ${FMT} ${WIDTH}x${HEIGHT}@${FPS}, dur=${DURATION}s, save_every=${SAVE_EVERY})"
echo "[CMD] ${CMD[*]}"

# Run capture strictly without masking exit code.
CAPTURE_RC=0
set +e
"${CMD[@]}" 2>&1 | tee "${OUT_DIR}/capture.log"
CAPTURE_RC="${PIPESTATUS[0]}"
set -e

END_ISO="$(date -Iseconds)"
ANALYZE_RC=99
ANALYZE_CMD=(
  "${PYTHON_BIN}" "${SCRIPT_DIR}/w01_analyze.py"
  --csv "${CSV_OUT}"
  --out-dir "${OUT_DIR}/analysis"
  --expected-width "${WIDTH}"
  --expected-height "${HEIGHT}"
  --expected-fmt "${FMT}"
  --min-frames "${MIN_FRAMES}"
  --min-valid-ratio "${MIN_VALID_RATIO}"
)
if [[ -f "${CAP_JSON}" ]]; then
  ANALYZE_CMD+=(--capture-summary "${CAP_JSON}")
fi
if [[ "${SAVE_EVERY}" -gt 0 && -f "${PACK_OUT}" ]]; then
  ANALYZE_CMD+=(--pack "${PACK_OUT}")
fi

if [[ -f "${CSV_OUT}" ]]; then
  set +e
  "${ANALYZE_CMD[@]}" 2>&1 | tee "${OUT_DIR}/analyze.log"
  ANALYZE_RC="${PIPESTATUS[0]}"
  set -e
else
  echo "[WARN] frames.csv not produced; skipping analysis." >&2
fi

# Save machine-readable manifest (strictly recording both exit codes).
"${PYTHON_BIN}" - "${MANIFEST}" "${RUN_ID}" "${PROFILE}" "${GIT_COMMIT}" "${START_ISO}" "${END_ISO}" \
  "${CAPTURE_RC}" "${ANALYZE_RC}" "${DEV}" "${FMT}" "${WIDTH}" "${HEIGHT}" "${FPS}" "${DURATION}" \
  "${SAVE_EVERY}" "${CONSUMER_DELAY_MS}" "${INLINE_DELAY_MS}" "${QUEUE_CAP}" "${CMD[*]}" <<'PY'
import json, sys
(path, run_id, profile, commit, start_iso, end_iso, cap_rc, ana_rc, dev, fmt,
 w, h, fps, dur, save_every, c_delay, i_delay, q_cap, cmd) = sys.argv[1:]
manifest = {
    "run_id": run_id,
    "profile": profile,
    "git_commit": commit,
    "start_time": start_iso,
    "end_time": end_iso,
    "device": dev,
    "format": fmt,
    "width": int(w),
    "height": int(h),
    "requested_fps": int(fps),
    "duration_s": float(dur),
    "save_every": int(save_every),
    "consumer_delay_ms": int(c_delay),
    "inline_delay_ms": int(i_delay),
    "queue_cap": int(q_cap),
    "command": cmd,
    "capture_rc": int(cap_rc),
    "analyze_rc": int(ana_rc),
    "overall_pass": (int(cap_rc) == 0 and int(ana_rc) == 0),
}
with open(path, "w", encoding="utf-8") as f:
    json.dump(manifest, f, indent=2, ensure_ascii=False)
    f.write("\n")
PY

echo "[MANIFEST] ${MANIFEST} (capture_rc=${CAPTURE_RC}, analyze_rc=${ANALYZE_RC})"
if [[ "${CAPTURE_RC}" -ne 0 ]]; then
  echo "[FAIL] capture exited with ${CAPTURE_RC}" >&2
  exit "${CAPTURE_RC}"
fi
if [[ "${ANALYZE_RC}" -ne 0 ]]; then
  echo "[FAIL] analysis exited with ${ANALYZE_RC}" >&2
  exit "${ANALYZE_RC}"
fi
echo "[PASS] ${RUN_ID}"
