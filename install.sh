#!/usr/bin/env bash
set -euo pipefail

# Refactor_Aim one-command setup script.
# - Non-Ubuntu (e.g. macOS): installs OmniScope CLI only.
# - Ubuntu: builds param_check (if missing), installs OmniScope CLI + stayon-sliver,
#           writes ~/.config/omniscope/binding.json, initializes ~/.config/ckyf_auto_aim/robot.yaml
#           (if missing), and enables/starts stayon-sliver as a systemd boot service.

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
  echo "[install] Configuring systemd autostart service: ${SERVICE_FILE}"
  "${SUDO_CMD[@]}" tee "${SERVICE_FILE}" >/dev/null <<EOF
[Unit]
Description=Stayon Sliver Daemon (OmniScope robot agent)
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
User=${RUN_USER}
Group=${RUN_GROUP}
Environment=HOME=${RUN_HOME}
Environment=PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin:${RUN_HOME}/.local/bin
Environment=QT_QPA_PLATFORM=offscreen
WorkingDirectory=${RUN_HOME}
ExecStart=${STAYON_BIN}
Restart=always
RestartSec=3

[Install]
WantedBy=multi-user.target
EOF

  # Remove XDG desktop autostart entry to avoid launching a duplicate instance on login.
  if [[ -f /etc/xdg/autostart/stayon.desktop ]]; then
    echo "[install] Removing /etc/xdg/autostart/stayon.desktop to avoid duplicate launch..."
    "${SUDO_CMD[@]}" rm -f /etc/xdg/autostart/stayon.desktop
  fi

  if command -v systemctl >/dev/null 2>&1 && [[ -d /run/systemd/system ]]; then
    pkill -x stayon-sliver 2>/dev/null || true
    "${SUDO_CMD[@]}" systemctl daemon-reload
    "${SUDO_CMD[@]}" systemctl enable stayon-sliver.service
    "${SUDO_CMD[@]}" systemctl restart stayon-sliver.service
    echo "[install] stayon-sliver.service enabled and started."
  else
    echo "[install] Wrote ${SERVICE_FILE}. Run 'systemctl enable --now stayon-sliver.service' in a systemd environment."
  fi
fi

echo "[install] Done."
