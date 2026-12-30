#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TARGET_PATH="${1:-${HOME}/.config/ckyf_auto_aim/robot.yaml}"
LINK_PATH="${SCRIPT_DIR}/robot.yaml"

if [[ -e "${LINK_PATH}" && ! -L "${LINK_PATH}" ]]; then
  echo "[link] Error: ${LINK_PATH} already exists and is not a symlink. Please move or remove it first." >&2
  exit 1
fi

ln -sfn "${TARGET_PATH}" "${LINK_PATH}"
echo "[link] Created symlink: ${LINK_PATH} -> ${TARGET_PATH}"

if [[ ! -f "${TARGET_PATH}" ]]; then
  echo "[link] Note: ${TARGET_PATH} does not exist yet. Run ./install.sh or param_check --init to initialize it."
fi
