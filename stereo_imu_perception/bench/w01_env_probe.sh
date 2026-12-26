#!/usr/bin/env bash
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
DEV="${1:-}"
TS="$(date +%Y%m%d_%H%M%S)"
OUT_DIR="${REPO_ROOT}/data/runs/probe_${TS}"
mkdir -p "${OUT_DIR}"

echo "=== W01 Read-Only Environment Probe ===" | tee "${OUT_DIR}/probe.txt"
echo "timestamp: $(date -Iseconds)" | tee -a "${OUT_DIR}/probe.txt"
echo "repo_root: ${REPO_ROOT}" | tee -a "${OUT_DIR}/probe.txt"
echo "git_commit: $(git -C "${REPO_ROOT}" rev-parse --short HEAD 2>/dev/null || echo 'no-git')" | tee -a "${OUT_DIR}/probe.txt"

echo "" | tee -a "${OUT_DIR}/probe.txt"
echo "--- uname -a ---" | tee -a "${OUT_DIR}/probe.txt"
uname -a | tee -a "${OUT_DIR}/probe.txt"

echo "" | tee -a "${OUT_DIR}/probe.txt"
echo "--- /usr/bin/python3 packages ---" | tee -a "${OUT_DIR}/probe.txt"
if [[ -x /usr/bin/python3 ]]; then
  /usr/bin/python3 -c 'import sys, importlib.util as u; print("python:", sys.version.split()[0]); print({m: bool(u.find_spec(m)) for m in ["numpy","matplotlib","cv2","PIL"]})' | tee -a "${OUT_DIR}/probe.txt"
else
  echo "MISSING /usr/bin/python3" | tee -a "${OUT_DIR}/probe.txt"
fi

echo "" | tee -a "${OUT_DIR}/probe.txt"
echo "--- lsusb -t ---" | tee -a "${OUT_DIR}/probe.txt"
if command -v lsusb >/dev/null 2>&1; then
  lsusb -t 2>&1 | tee -a "${OUT_DIR}/probe.txt"
else
  echo "lsusb not installed" | tee -a "${OUT_DIR}/probe.txt"
fi

echo "" | tee -a "${OUT_DIR}/probe.txt"
echo "--- /dev/video* & /dev/v4l/by-id ---" | tee -a "${OUT_DIR}/probe.txt"
ls -la /dev/video* /dev/v4l/by-id/* 2>&1 | tee -a "${OUT_DIR}/probe.txt"
VIDEO_PRESENT=$?

if [[ ${VIDEO_PRESENT} -ne 0 ]] && ! ls /dev/video* >/dev/null 2>&1; then
  echo "" | tee -a "${OUT_DIR}/probe.txt"
  echo "[INFO] No /dev/video* found in WSL2." | tee -a "${OUT_DIR}/probe.txt"
  echo "[HINT] In elevated Windows PowerShell run:" | tee -a "${OUT_DIR}/probe.txt"
  echo "       usbipd list" | tee -a "${OUT_DIR}/probe.txt"
  echo "       usbipd attach --wsl --busid <DV20_BUSID>" | tee -a "${OUT_DIR}/probe.txt"
  echo "[SAVED] ${OUT_DIR}/probe.txt"
  exit 2
fi

if ! command -v v4l2-ctl >/dev/null 2>&1; then
  echo "[WARN] v4l2-ctl not installed (sudo apt install v4l-utils)." | tee -a "${OUT_DIR}/probe.txt"
  exit 3
fi

echo "" | tee -a "${OUT_DIR}/probe.txt"
echo "--- v4l2-ctl --list-devices ---" | tee -a "${OUT_DIR}/probe.txt"
v4l2-ctl --list-devices 2>&1 | tee -a "${OUT_DIR}/probe.txt"

if [[ -z "${DEV}" ]]; then
  DEV="$(ls /dev/video* 2>/dev/null | head -n 1 || true)"
fi

if [[ -n "${DEV}" && -e "${DEV}" ]]; then
  echo "" | tee -a "${OUT_DIR}/probe.txt"
  echo "--- v4l2-ctl -d ${DEV} --all ---" | tee -a "${OUT_DIR}/probe.txt"
  v4l2-ctl -d "${DEV}" --all 2>&1 | tee -a "${OUT_DIR}/probe.txt"

  echo "" | tee -a "${OUT_DIR}/probe.txt"
  echo "--- v4l2-ctl -d ${DEV} --list-formats-ext ---" | tee -a "${OUT_DIR}/probe.txt"
  v4l2-ctl -d "${DEV}" --list-formats-ext 2>&1 | tee -a "${OUT_DIR}/probe.txt"

  echo "" | tee -a "${OUT_DIR}/probe.txt"
  echo "--- v4l2-ctl -d ${DEV} --list-ctrls ---" | tee -a "${OUT_DIR}/probe.txt"
  v4l2-ctl -d "${DEV}" --list-ctrls 2>&1 | tee -a "${OUT_DIR}/probe.txt"
else
  echo "[ERROR] Requested device not found: ${DEV}" | tee -a "${OUT_DIR}/probe.txt"
  exit 2
fi

echo ""
echo "[SAVED] ${OUT_DIR}/probe.txt"
