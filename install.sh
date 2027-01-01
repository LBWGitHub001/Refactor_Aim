#!/usr/bin/env bash
set -euo pipefail

# Refactor_Aim one-command setup script.
# - Non-Ubuntu (e.g. macOS): installs OmniScope CLI only.
# - Ubuntu: builds param_check (if missing), installs OmniScope CLI + stayon-sliver,
#           writes ~/.config/omniscope/binding.json, initializes ~/.config/ckyf_auto_aim/robot.yaml
#           (if missing), and configures stayon-sliver desktop autostart (XDG autostart).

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

"${SCRIPT_DIR}/configs/link_robot_config.sh" "${TARGET_PATH}"

ENABLE_STAYON_SERVICE=1
for arg in "$@"; do
  if [[ "${arg}" == "--no-stayon" ]]; then
    ENABLE_STAYON_SERVICE=0
  fi
done

if [[ "${ENABLE_STAYON_SERVICE}" -eq 1 ]] && command -v stayon-sliver >/dev/null 2>&1; then
  STAYON_BIN="$(command -v stayon-sliver)"
  RUN_USER="${SUDO_USER:-$(id -un)}"
  RUN_GROUP="$(id -gn "${RUN_USER}")"
  RUN_HOME="$(getent passwd "${RUN_USER}" | cut -d: -f6 || true)"
  if [[ -z "${RUN_HOME}" ]]; then
    RUN_HOME="${HOME}"
  fi
  SUDO_CMD=()
  if [[ ${EUID} -ne 0 ]]; then
    SUDO_CMD=(sudo)
  fi

  SERVICE_FILE="/etc/systemd/system/stayon-sliver.service"
  if [[ -f "${SERVICE_FILE}" ]]; then
    echo "[install] Removing legacy headless systemd service: ${SERVICE_FILE}"
    if command -v systemctl >/dev/null 2>&1 && [[ -d /run/systemd/system ]]; then
      "${SUDO_CMD[@]}" systemctl disable --now stayon-sliver.service 2>/dev/null || true
    fi
    "${SUDO_CMD[@]}" rm -f "${SERVICE_FILE}"
    if command -v systemctl >/dev/null 2>&1 && [[ -d /run/systemd/system ]]; then
      "${SUDO_CMD[@]}" systemctl daemon-reload 2>/dev/null || true
    fi
  fi

  AUTOSTART_DIR="${RUN_HOME}/.config/autostart"
  AUTOSTART_FILE="${AUTOSTART_DIR}/stayon.desktop"
  mkdir -p "${AUTOSTART_DIR}"
  cat > "${AUTOSTART_FILE}" <<EOF
[Desktop Entry]
Type=Application
Name=Stayon
Comment=NUC 机器值守：休眠 / 唤起与白名单配方
Exec=${STAYON_BIN}
Icon=stayon
Terminal=false
Categories=System;Utility;
StartupNotify=false
Hidden=false
X-GNOME-Autostart-enabled=true
X-GNOME-UsesNotifications=true
EOF
  if [[ -n "${SUDO_USER:-}" ]]; then
    chown "${RUN_USER}:${RUN_GROUP}" "${AUTOSTART_DIR}" "${AUTOSTART_FILE}"
  fi
  echo "[install] Configured desktop autostart: ${AUTOSTART_FILE}"

  pkill -x stayon-sliver 2>/dev/null || true
  if [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]; then
    nohup "${STAYON_BIN}" >/dev/null 2>&1 &
    echo "[install] stayon-sliver desktop autostart enabled and started."
  else
    echo "[install] stayon-sliver desktop autostart enabled (will launch automatically on desktop login)."
  fi
fi

echo "[install] Done."
