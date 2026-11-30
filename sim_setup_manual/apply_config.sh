#!/usr/bin/env bash
set -euo pipefail

# Applies the sim configuration captured from /home/raytheon, installs the
# build dependencies, and rebuilds the affected ROS 2 packages.
#
# Usage: ./apply_config.sh [--dry-run] [--skip-deps]
#   --dry-run    show what would be done; change nothing
#   --skip-deps  do not install apt packages or Micro-XRCE-DDS-Gen
#
# The files/ directory holds paths relative to the home folder, for example:
#   files/ardu_ws/src/ardupilot_gazebo/config/gazebo-iris-gimbal.parm
# Some entries are stored with a leading home/raytheon/ prefix, for example:
#   files/home/raytheon/Documents/raytheon-avc-project/UV/ROS2/noGPSMission.py
# The prefix is removed, so both forms install under INSTALL_ROOT (default:
# $HOME, which must be /home/raytheon).
#
# Do not run this script with sudo. It calls sudo itself for the apt install
# and will ask for your password.

DRY_RUN=0
SKIP_DEPS=0
for arg in "$@"; do
  case "$arg" in
    --dry-run)   DRY_RUN=1 ;;
    --skip-deps) SKIP_DEPS=1 ;;
    *) echo "Unknown option: $arg" >&2; echo "Usage: $0 [--dry-run] [--skip-deps]" >&2; exit 1 ;;
  esac
done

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

# ---------------------------------------------------------------------------
# 1. Copy the project files into place
# ---------------------------------------------------------------------------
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

# ---------------------------------------------------------------------------
# 2. Ensure PATH & Install build dependencies
# ---------------------------------------------------------------------------
MICRO_XRCE_DIR="$HOME/Micro-XRCE-DDS-Gen"

ensure_paths() {
  # Always export local tool paths for this session, even if --skip-deps is passed
  if [[ -d "$MICRO_XRCE_DIR/scripts" ]]; then
    export PATH="$PATH:$MICRO_XRCE_DIR/scripts"
  fi
  if [[ -d "$HOME/.local/bin" ]]; then
    export PATH="$PATH:$HOME/.local/bin"
  fi
}

install_apt_deps() {
  sudo apt update
  sudo apt install -y rapidjson-dev libgz-sim8-dev libopencv-dev \
    libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
    gstreamer1.0-plugins-bad gstreamer1.0-libav gstreamer1.0-gl
}

install_micro_xrce_dds_gen() {
  ensure_paths

  # Check if microxrceddsgen is already runnable (both script and built JAR exist)
  if command -v microxrceddsgen >/dev/null 2>&1 && microxrceddsgen -version >/dev/null 2>&1; then
    echo "microxrceddsgen already installed and working; skipping build."
    return
  fi

  sudo apt update
  sudo apt install -y default-jdk

  if [[ ! -d "$MICRO_XRCE_DIR" ]]; then
    (cd "$HOME" && git clone --recurse-submodules https://github.com/ardupilot/Micro-XRCE-DDS-Gen.git)
  else
    (cd "$MICRO_XRCE_DIR" && git submodule update --init --recursive)
  fi

  (cd "$MICRO_XRCE_DIR" && ./gradlew assemble)

  # Persist the PATH change for future terminals, and use it in this script.
  if ! grep -qF "Micro-XRCE-DDS-Gen/scripts" "$HOME/.bashrc" 2>/dev/null; then
    echo "export PATH=\"\$PATH:$HOME/Micro-XRCE-DDS-Gen/scripts\"" >> "$HOME/.bashrc"
  fi
  ensure_paths
  microxrceddsgen -version
}

if [[ $DRY_RUN -eq 1 ]]; then
  if [[ $SKIP_DEPS -eq 0 ]]; then
    echo "[dry-run] would install apt packages: rapidjson-dev libgz-sim8-dev libopencv-dev"
    echo "[dry-run]   libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev gstreamer1.0-plugins-bad"
    echo "[dry-run]   gstreamer1.0-libav gstreamer1.0-gl"
    echo "[dry-run] would install Micro-XRCE-DDS-Gen into $MICRO_XRCE_DIR (default-jdk, git clone, gradlew assemble)"
  else
    echo "[dry-run] skipping dependency installation (--skip-deps)."
  fi
elif [[ $SKIP_DEPS -eq 1 ]]; then
  echo "Skipping dependency installation (--skip-deps)."
  ensure_paths
else
  install_apt_deps
  install_micro_xrce_dds_gen
fi

# ---------------------------------------------------------------------------
# 3. Rebuild the affected ROS 2 packages (and the workspace packages they need)
# ---------------------------------------------------------------------------
if [[ $DRY_RUN -eq 1 ]]; then
  echo "[dry-run] would rebuild (with their workspace dependencies): ardupilot_gazebo ardupilot_sitl_models ardupilot_gz_bringup ardupilot_gz_gazebo"
  exit 0
fi

# Fail early with a clear message if microxrceddsgen is still missing before colcon starts
if ! command -v microxrceddsgen >/dev/null 2>&1; then
  echo "Error: 'microxrceddsgen' not found on PATH ($PATH)." >&2
  echo "Re-run without --skip-deps so Micro-XRCE-DDS-Gen can be installed." >&2
  exit 1
fi

if [[ ! -d "$WS/src/micro-ROS-Agent" ]]; then
  git clone -b humble https://github.com/micro-ROS/micro_ros_msgs.git "$WS/src/micro_ros_msgs"
  git clone -b humble https://github.com/micro-ROS/micro-ROS-Agent.git "$WS/src/micro-ROS-Agent"
fi

WS="${ARDU_WS:-$INSTALL_ROOT/ardu_ws}"
if [[ -d "$WS" ]]; then
  echo "Rebuilding ROS workspace at $WS ..."
  set +u   # ROS setup.bash reads unset variables
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  set -u
  export GZ_VERSION=harmonic

  (
    cd "$WS"
    colcon build --packages-select ardupilot_gazebo ardupilot_sitl_models ardupilot_gz_bringup ardupilot_gz_gazebo
    set +u
    # shellcheck disable=SC1091
    source install/setup.bash
    set -u
    colcon build --packages-up-to ardupilot_gazebo ardupilot_sitl_models ardupilot_gz_bringup ardupilot_gz_gazebo
  )

  echo "Build complete. Source before running: source $WS/install/setup.bash"
else
  echo "Workspace $WS not found; skipped colcon build." >&2
fi