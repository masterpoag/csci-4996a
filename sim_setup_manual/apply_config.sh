#!/usr/bin/env bash
set -euo pipefail

# Applies the exact sim configuration captured from /home/raytheon.
# Run from anywhere: ./apply_config.sh [--dry-run]

DRY_RUN=0
if [[ "${1:-}" == "--dry-run" ]]; then
  DRY_RUN=1
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
FILES_DIR="$SCRIPT_DIR/files"
TARGET_ROOT="/"

copy_file() {
  local src="$1"
  local rel="${src#"$FILES_DIR"/}"
  local dst="$TARGET_ROOT$rel"
  if [[ $DRY_RUN -eq 1 ]]; then
    echo "[dry-run] install -D \"$src\" \"$dst\""
    return
  fi
  install -D -m "$(stat -c '%a' "$src")" "$src" "$dst"
  echo "installed $dst"
}

if [[ ! -d "$FILES_DIR" ]]; then
  echo "Missing files directory: $FILES_DIR" >&2
  exit 1
fi

while IFS= read -r -d '' src; do
  copy_file "$src"
done < <(find "$FILES_DIR" -type f -print0)

if [[ $DRY_RUN -eq 1 ]]; then
  echo "[dry-run] would rebuild: ardupilot_gazebo ardupilot_sitl_models ardupilot_gz_bringup ardupilot_gz_gazebo"
  exit 0
fi

# Rebuild affected packages. Adjust paths if your workspace differs.
WS="${ARDU_WS:-/home/raytheon/ardu_ws}"
if [[ -d "$WS" ]]; then
  echo "Rebuilding ROS workspace at $WS ..."
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  (cd "$WS" && colcon build --packages-select ardupilot_gazebo ardupilot_sitl_models ardupilot_gz_bringup ardupilot_gz_gazebo)
  echo "Build complete. Source before running: source $WS/install/setup.bash"
else
  echo "Workspace $WS not found; skipped colcon build." >&2
fi
