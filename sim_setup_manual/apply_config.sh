#!/usr/bin/env bash
set -euo pipefail

# Applies the sim configuration captured from /home/raytheon.
# Run from anywhere: ./apply_config.sh [--dry-run]
#
# The files/ directory holds paths relative to the home folder, for example:
#   files/ardu_ws/src/ardupilot_gazebo/config/gazebo-iris-gimbal.parm
# Some entries are stored with a leading home/raytheon/ prefix, for example:
#   files/home/raytheon/Documents/raytheon-avc-project/UV/ROS2/noGPSMission.py
# The prefix is removed, so both forms install under INSTALL_ROOT (default:
# $HOME, which must be /home/raytheon). Do not run this script with sudo.

DRY_RUN=0
if [[ "${1:-}" == "--dry-run" ]]; then
  DRY_RUN=1
fi

if [[ $EUID -eq 0 ]]; then
  echo "Do not run this script as root or with sudo; it would create root-owned files." >&2
  exit 1
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FILES_DIR="$SCRIPT_DIR/files"
INSTALL_ROOT="${INSTALL_ROOT:-$HOME}"
INSTALL_ROOT="${INSTALL_ROOT%/}"

if [[ ! -d "$FILES_DIR" ]]; then
  echo "Missing files directory: $FILES_DIR" >&2
  exit 1
fi

if [[ "$INSTALL_ROOT" != "/home/raytheon" ]]; then
  echo "Warning: installing under $INSTALL_ROOT, not /home/raytheon." >&2
  echo "The launch files and scripts expect /home/raytheon; use a user named raytheon." >&2
fi
echo "Installing into: $INSTALL_ROOT"

copy_file() {
  local src="$1"
  local rel="${src#"$FILES_DIR"/}"
  rel="${rel#home/raytheon/}"   # accept entries stored as home/raytheon/...
  local dst="$INSTALL_ROOT/$rel"
  if [[ $DRY_RUN -eq 1 ]]; then
    echo "[dry-run] install -D \"$src\" \"$dst\""
    return
  fi
  install -D -m "$(stat -c '%a' "$src")" "$src" "$dst"
  echo "installed $dst"
}

while IFS= read -r -d '' src; do
  copy_file "$src"
done < <(find "$FILES_DIR" -type f -print0)

if [[ $DRY_RUN -eq 1 ]]; then
  echo "[dry-run] would rebuild (with their workspace dependencies): ardupilot_gazebo ardupilot_sitl_models ardupilot_gz_bringup ardupilot_gz_gazebo"
  exit 0
fi

# Rebuild affected packages. Adjust ARDU_WS if your workspace differs.
WS="${ARDU_WS:-$INSTALL_ROOT/ardu_ws}"
if [[ -d "$WS" ]]; then
  echo "Rebuilding ROS workspace at $WS ..."
  # shellcheck disable=SC1091
  if ! command -v microxrceddsgen >/dev/null 2>&1; then
    echo "Warning: microxrceddsgen (Micro-XRCE-DDS-Gen) is not on PATH; building ardupilot_sitl will fail." >&2
    echo "See the README, Section 2, for how to install it." >&2
  fi
  set +u   # ROS setup.bash reads unset variables
  source /opt/ros/humble/setup.bash
  set -u
  export GZ_VERSION=harmonic
  (cd "$WS" && colcon build --packages-up-to ardupilot_gazebo ardupilot_sitl_models ardupilot_gz_bringup ardupilot_gz_gazebo)
  echo "Build complete. Source before running: source $WS/install/setup.bash"
else
  echo "Workspace $WS not found; skipped colcon build." >&2
fi