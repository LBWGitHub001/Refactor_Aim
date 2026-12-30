#!/usr/bin/env bash
set -euo pipefail

# Refactor_Aim one-command setup script.
# - Non-Ubuntu (e.g. macOS): installs OmniScope CLI only.
# - Ubuntu: builds param_check (if missing), installs OmniScope CLI + stayon-sliver,
#           writes ~/.config/omniscope/binding.json, initializes ~/.config/ckyf_auto_aim/robot.yaml
#           (if missing), and restarts stayon-sliver when running in a graphical session.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
OMNISCOPE_INSTALL="${SCRIPT_DIR}/library/OmniScope/install.sh"

IS_UBUNTU=0
if [[ "$(uname -s)" == "Linux" && -f /etc/os-release ]]; then
  if grep -qE '^ID=("?)ubuntu\1$' /etc/os-release; then
    IS_UBUNTU=1
  fi
fi

if [[ "${IS_UBUNTU}" -ne 1 ]]; then
  echo "[install] Non-Ubuntu OS detected; installing OmniScope CLI only."
  exec "${OMNISCOPE_INSTALL}" "$@"
fi

TARGET_PATH="${HOME}/.config/ckyf_auto_aim/robot.yaml"
TEMPLATE_PATH="${SCRIPT_DIR}/configs/robot.template.yaml"
BACKUP_DIR="${HOME}/.config/ckyf_auto_aim/backups"

CHECKER_BIN=""
if [[ -x "${SCRIPT_DIR}/build/tools/param_check" ]]; then
  CHECKER_BIN="${SCRIPT_DIR}/build/tools/param_check"
elif [[ -x "${SCRIPT_DIR}/cmake-build-debug/tools/param_check" ]]; then
  CHECKER_BIN="${SCRIPT_DIR}/cmake-build-debug/tools/param_check"
else
  echo "[install] Building param_check..."
  cmake -S "${SCRIPT_DIR}" -B "${SCRIPT_DIR}/build"
  cmake --build "${SCRIPT_DIR}/build" --target param_check -j"$(nproc)"
  CHECKER_BIN="${SCRIPT_DIR}/build/tools/param_check"
fi

"${OMNISCOPE_INSTALL}" \
  --target "${TARGET_PATH}" \
  --template "${TEMPLATE_PATH}" \
  --checker "${CHECKER_BIN}" \
  --backup-dir "${BACKUP_DIR}" \
  "$@"

if [[ ! -f "${TARGET_PATH}" ]]; then
  echo "[install] Initializing ${TARGET_PATH} from template..."
  "${CHECKER_BIN}" --init --target "${TARGET_PATH}" --template "${TEMPLATE_PATH}"
else
  echo "[install] Keeping existing ${TARGET_PATH}"
fi

if command -v stayon-sliver >/dev/null 2>&1 && [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]; then
  echo "[install] Restarting stayon-sliver..."
  pkill -x stayon-sliver 2>/dev/null || true
  nohup stayon-sliver >/dev/null 2>&1 &
fi

echo "[install] Done."
