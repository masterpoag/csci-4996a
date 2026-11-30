# ArduPilot + Gazebo Sim + ROS 2 + SLAM Toolbox — Setup Manual

Captured from the working environment on `/home/raytheon` (initial capture 2026-11-27, refreshed 2026-11-29). This manual documents the exact configuration, modified files, installable tools, verification logs, and a script to copy the config files into place.

## 1. Environment

| Item | Value |
|---|---|
| OS | Ubuntu 22.04.5 LTS, kernel 6.8.0-149-generic (bare metal Dell Latitude 5521 laptop; hostname `raytheon-VirtualBox` is a leftover name, not a VM) |
| ROS 2 | Humble Hawksbill, `ROS_DISTRO=humble`, `ROS_VERSION=2` |
| Gazebo | Gazebo Sim Harmonic, `gz sim` 8.15.0 (`gz-harmonic` 1.0.0) |
| Python | 3.10.12 |
| pip | 26.2.1 (user site) |
| ArduPilot | `/home/raytheon/ardu_ws/src/ardupilot`, branch `master`, commit `3e2234d2b3` |
| ardupilot_gz | commit `8df4dc1` (+ local edits) |
| ardupilot_gazebo | commit `cc0290d` (+ local edits) |
| ardupilot_sitl_models | commit `d5d6017` (+ local edits) |

### Key installed packages (apt/ros)

ROS 2 / Gazebo / sim:
- `ros-humble-desktop`/Humble core ROS packages (standard Humble install)
- `ros-humble-ros-gz`, `ros-humble-ros-gz-sim`, `ros-humble-ros-gz-bridge`, `ros-humble-ros-gz-image`, `ros-humble-ros-gz-interfaces`
- `ros-humble-slam-toolbox` (required for SLAM)
- `ros-humble-nav2-*`, `ros-humble-nav2-bringup` (installed; Nav2 TB3 Gazebo Classic demo not usable without `gazebo_ros`/`gzserver`)
- `ros-humble-rviz2`
- `ros-humble-robot-state-publisher`, `ros-humble-tf2-ros`, `ros-humble-tf2-tools`
- `ros-humble-topic-tools` (used by launch; relay available)
- `ros-humble-mavros`, `ros-humble-mavros-msgs`, `ros-humble-mavros-extras`
- `ros-humble-micro-ros-msgs`
- `ros-humble-cv-bridge`, `ros-humble-image-transport*`
- `gz-harmonic`, `gz-sim8-cli`, `gz-tools2`, `gz-launch7-cli`, `gz-transport13-cli`

Python/system:
- `python3-numpy`, `python3-opencv`, `python3-yaml`
- `pymavlink==2.4.50` (pip, user install)
- `mavproxy.py` at `~/.local/bin/mavproxy.py`

To capture your current exact package list:
```bash
dpkg -l | grep -E '^ii\s+(ros-humble-|gz-|python3-(pymavlink|opencv|numpy|yaml))'
pip3 show pymavlink
```

## 2. Workspace layout

```
/home/raytheon/ardu_ws/                  # ROS 2 colcon workspace
  src/
    ardupilot/                           # ArduPilot source (SITL binaries built here)
    ardupilot_gz/                        # ROS 2 launch/bridge/RViz configs
    ardupilot_gazebo/                    # Gazebo models/plugins/config (.parm)
    ardupilot_sitl_models/               # SITL model SDFs (r1_rover, etc.)
/home/raytheon/Documents/raytheon-avc-project/
  UV/ROS2/cube_relay.py                  # cube detection / auto-center relay
  UV/ROS2/GPSSweaping.py                 # GPS sweep helper
  UV/ROS2/MAVlink.py                     # ArduCopter MAVLink controller
  UV/ROS2/camera_viewer.py               # camera debug viewer
  UV/ROS2/combined_controller.py         # combined vehicle controller
  UV/ROS2/noGPSMission.py                # TF/ExternalNav no-GPS cube mission
  UV/ROS2/rover.py                       # ArduRover MAVLink controller
  code/logger.py
  code/vision/vision_config.py
  code/camera/vision_config.py
  config/vision.yaml
```

`UV/ROS2/cube_relay copy 2.py` is no longer in the source tree; an archived copy is retained under `files/` for reproduction.

Build (from workspace root):
```bash
source /opt/ros/humble/setup.bash
cd /home/raytheon/ardu_ws
colcon build --packages-select ardupilot_gazebo ardupilot_sitl_models ardupilot_gz_bringup ardupilot_gz_gazebo
source install/setup.bash
```

## 3. Configuration changes (exact files in `files/`)

The `files/` directory mirrors absolute paths. `apply_config.sh` installs them.

### 3.1 ArduPilot Gazebo model/params (`ardupilot_gazebo`)

| File | Purpose |
|---|---|
| `ardu_ws/src/ardupilot_gazebo/config/gazebo-iris-gimbal.parm` | Adds `VISO_TYPE 3` (MAVLink ODOMETRY, initialized at boot) and gentle GUIDED motion: `LOIT_SPEED_MS/ACC_MAX_M/BRK_ACC_M/BRK_JRK_M=0.15`, `RTL_SPEED_MS=0.15`, `WP_ACC/WP_ACC_CNR=0.05`, `WP_ACC_Z=0.3`. |
| `ardu_ws/src/ardupilot_gazebo/config/rover-externalnav.parm` | Rover: `VISO_TYPE 3` and `EK3_SRC2_POSXY/VELXY/POSZ/VELZ/YAW=6` (EXTNAV). Included via `rover_defaults` in the combined launch. |
| `ardu_ws/src/ardupilot_gazebo/models/iris_nadir/model.sdf` | Fixed nadir RGB camera (640x480, R8G8B8, 30 Hz, hfov 1.2, optical axis rotated down). Restores LiftDrag/ApplyJointForce plugins. |

### 3.2 SITL models (`ardupilot_sitl_models`)

| File | Purpose |
|---|---|
| `ardu_ws/src/ardupilot_sitl_models/Gazebo/models/r1_rover/model.sdf` | Adds 180° front `gpu_lidar` (`r1_rover/lidar`, 10 Hz, 0.1-12 m, pose `0.32 0 0.05`, `gz_frame_id=base_link`) and front camera (`camera_link` at `0.30 0 0.17`, 640x480, 15 Hz, `optical_frame_id=camera_link`). 180° avoids chassis self-hits at cube height. |

### 3.3 ROS 2 bringup (`ardupilot_gz_bringup`, `ardupilot_gz_gazebo`)

| File | Purpose |
|---|---|
| `.../launch/iris_nadir_r1_rover_my_world.launch.py` | Main combined launch: iris + r1_rover + SLAM + RViz. Iris yaw 0.0, `slam:=true` default. Adds static TF `map->odom` to connect drone odom tree to SLAM map tree. Passes `use_sim_time` to RViz. |
| `.../launch/iris_nadir_my_world.launch.py` | Iris-only nadir world launch. |
| `.../launch/slam_wildthumper_playpen.launch.py` | Wildthumper playpen + SLAM Toolbox + RViz (with `use_sim_time`). |
| `.../launch/wildthumper_playpen.launch.py` | Wildthumper playpen (adds `use_sim_time` to RViz). |
| `.../launch/robots/iris_nadir.launch.py` | Iris nadir robot launch helper. |
| `.../launch/robots/r1_rover.launch.py` | R1 robot launch; prefixes `base_link`/`odom`/camera optical frame with `frame_prefix` so rover TF stays isolated. |
| `.../launch/robots/robot.launch.py` | Generic robot launch: adds `frame_prefix`, `tf_topic`, `tf_static_topic` args; passes frame prefix to `robot_state_publisher`; relays gz TF to configured topic. |
| `.../launch/robots/iris_lidar.launch.py` | Keeps `model://` URIs for sdformat_urdf/SDF_PATH resolution (fixes lidar include resolution). |
| `.../config/r1_rover_bridge.yaml` | Bridges odom/joint states/TF/IMU/air pressure, `/r1_rover/lidar`→`scan`, and camera image/camera_info. |
| `.../config/iris_nadir_bridge.yaml` | Iris nadir camera/clock/odom/TF/IMU/mag/navsat/battery bridge. |
| `.../config/slam_toolbox_r1_rover.yaml` | SLAM Toolbox for R1: `odom_frame: r1_rover/odom`, `base_frame: r1_rover/base_link`, `scan_topic: /r1_rover/scan`, `mode: mapping`, `map_frame: map`, sim time. |
| `.../config/slam_toolbox_wildthumper.yaml` | Wildthumper SLAM config. |
| `.../rviz/iris_nadir_r1_rover.rviz` | RViz config: fixed frame `map`, displays for SLAM Map (`/map`), Rover Scan (`/r1_rover/scan`), TF, RobotModel, camera. Odometry TF filter size raised to 200, heavy topic depths set to 1, frame rate 15 to avoid VM load message-filter drops. |
| `ardu_ws/src/ardupilot_gz/ardupilot_gz_gazebo/worlds/my_world.sdf` | My world with 4 colored 146 mm cubes; the black cube is now charcoal (`ambient 0.12`, `diffuse 0.22`, `specular 0.2`) so YOLO keeps edges in shadow. Sensors plugin `render_engine` is `ogre2` (required — `ogre` made `gpu_lidar` return 0.1 m). |

### 3.4 Application scripts (`raytheon-avc-project`)

| File | Purpose |
|---|---|
| `Documents/raytheon-avc-project/UV/ROS2/cube_relay.py` | Cube detection/auto-center relay. |
| `Documents/raytheon-avc-project/UV/ROS2/noGPSMission.py` | Integrated no-GPS mission: publishes drone and rover ODOMETRY from shared `map` TF, configures EKF source set 2, skips GPS legs, and drives the rover by local offsets. Tolerates small sim-clock skew in TF stamps. |
| `Documents/raytheon-avc-project/UV/ROS2/cube_relay copy 2.py` | Archived ExternalNav relay variant from Trash; supplies the same TF-fed ODOMETRY behavior for drone-only runs. `noGPSMission.py` supersedes it. **Note**: drone `map->base_link` is ground-truth odom bridged through static `map->odom`, not SLAM-corrected. |
| `Documents/raytheon-avc-project/UV/ROS2/MAVlink.py` | ArduCopter controller. `configure_external_nav()` sets EKF2 ExternalNav sources; `VISO_TYPE=3` is supplied at boot by `gazebo-iris-gimbal.parm`. |
| `Documents/raytheon-avc-project/UV/ROS2/rover.py` | ArduRover controller: `configure_external_nav()`, `arm_local()`, `move_local()` use `MAV_FRAME_LOCAL_NED` targets and EKF source set 2. |
| `Documents/raytheon-avc-project/code/logger.py` | Logger used by UV scripts. |

## 4. How to apply this config on a matching machine

```bash
# 1) Copy files into place (and rebuild ardupilot_* packages)
cd /home/raytheon/sim_setup_manual
./apply_config.sh            # real install
./apply_config.sh --dry-run  # preview only

# 2) Source workspace
source /opt/ros/humble/setup.bash
source /home/raytheon/ardu_ws/install/setup.bash
```

The script assumes workspace at `/home/raytheon/ardu_ws` (override: `ARDU_WS=/path ./apply_config.sh`). It copies files with `install -D` preserving mode, then runs `colcon build --packages-select ardupilot_gazebo ardupilot_sitl_models ardupilot_gz_bringup ardupilot_gz_gazebo`.

## 5. Running

### Main combined sim (iris + r1 rover + SLAM + RViz)
```bash
source /opt/ros/humble/setup.bash
source /home/raytheon/ardu_ws/install/setup.bash
ros2 launch ardupilot_gz_bringup iris_nadir_r1_rover_my_world.launch.py
```
Useful args: `use_gz_sim_gui:=false`, `rviz:=false`, `slam:=false`, `spawn_iris:=false`, `spawn_rover:=false`.

### Verify SLAM/camera feeds
```bash
source /opt/ros/humble/setup.bash && source /home/raytheon/ardu_ws/install/setup.bash
ros2 topic hz /r1_rover/scan
ros2 topic hz /r1_rover/camera/image
ros2 topic hz /map
ros2 run tf2_ros tf2_echo map r1_rover/base_link
ros2 run tf2_ros tf2_echo map base_link          # drone (ground-truth odom via static map->odom)
```

### No-GPS TF/ExternalNav mission
```bash
source /opt/ros/humble/setup.bash
source /home/raytheon/ardu_ws/install/setup.bash
python3 /home/raytheon/Documents/raytheon-avc-project/UV/ROS2/noGPSMission.py Red --no-gps --auto-center
```
Defaults: drone TF `map->base_link`, rover TF `map->r1_rover/base_link`, drone `udpin:0.0.0.0:14550`, rover `udpin:0.0.0.0:14560` (`--rover-system-id 2`). The GUI requires camera frames and a cube click; the earlier `cube_relay copy 2.py` is archived in `files/` for drone-only reproduction.

## 6. Important operational notes

- **One Gazebo server only.** Duplicate `gz sim -s -r ...` causes duplicate `/clock` and broken TF. Check: `pgrep -af "gz sim"`.
- **Do not combine cleanup+launch in one shell command** when using `pkill -f` patterns that can match the launch command line; split into separate calls.
- **`VISO_TYPE` is boot-time.** Persisted in `gazebo-iris-gimbal.parm` (drone) and `rover-externalnav.parm` (rover); if changed at runtime, relaunch the affected vehicle.
- **Drone TF is not SLAM-corrected.** `map->odom` is static identity; drone pose is odometry/ground truth. Rover pose is SLAM-corrected (`map->r1_rover/odom`).
- **RViz "Message Filter dropping message ... queue is full"** is usually host CPU load/sim-time mismatch/display overload. Fixes applied: RViz `use_sim_time=true`, fixed frame `map`, static `map->odom`. If it persists, run headless Gazebo GUI (`use_gz_sim_gui:=false`) or disable heavy RViz displays.
- **Fresh TF listeners can take up to ~60 s** to discover both trees under heavy CPU load; `noGPSMission.py` waits 60 s for fresh drone TF and accepts small negative TF-age skew from sim-clock jitter.
- **my_world render engine must be `ogre2`.** `ogre` caused `gpu_lidar` to return 0.1 m ranges.
- **Dual-vehicle MAVProxy ports:** drone `--out 14550 --out 14551`, rover `--out 14560 --out 14551` (14551 is shared). Direct rover param reads work on `tcp:127.0.0.1:5772` or `5773`; `5770` is owned by the MAVProxy link.
- **Param reads:** request with 2 heartbeats then `param_request_list`; single `param_request_read` can be unreliable. TCP 5760 may be held by MAVProxy.
- **ArduCopter GUIDED:** custom mode 4; `WPNAV_SPEED`/`WPNAV_ACCEL` not present in 4.6-dev; use `WP_ACC`/`LOIT_*`/`RTL_SPEED_MS`.

## 7. Answers to highlighted appendix items

1. **ros_gz ↔ Gazebo Harmonic:** This machine runs ROS 2 Humble with `ros-humble-ros-gz*` 0.244.26 (Humble `ros_gz` branch) and Gazebo Sim Harmonic 8.15.0 from `packages.osrfoundation.org`. Upstream notes Humble's default ROS-repo pairing is Fortress; Humble+Harmonic is supported as a non-default pairing (OSRF also publishes `ros-humble-ros-gzharmonic`). The installed 0.244.26 bridge has been verified live with Harmonic topics (`/clock`, TF, cameras, lidar).
2. **Repository URLs / code location:** `ardupilot_sitl_models` remote is `https://github.com/ArduPilot/SITL_Models.git`; project code is `https://github.com/daggerscythe/raytheon-avc-project` (SSH remote `git@github.com:daggerscythe/raytheon-avc-project`), local path `/home/raytheon/Documents/raytheon-avc-project`.
3. **SITL startup:** One terminal runs the single launch command below; it starts all SITL/MAVProxy/bridge/SLAM/RViz processes. A second terminal runs the mission script. Optional third terminal for monitoring. Order inside the launch: Gazebo server → iris `parameter_bridge` → iris `micro_ros_agent` (UDP 2019) → `arducopter --instance 0 --sysid 1` → drone `mavproxy.py --master tcp:127.0.0.1:5760 --out 127.0.0.1:14550 --out 127.0.0.1:14551 --sitl 127.0.0.1:5501 --non-interactive` → rover `parameter_bridge` → rover `micro_ros_agent` (UDP 2029) → `ardurover --instance 1 --sysid 2` → rover `mavproxy.py --master tcp:127.0.0.1:5770 --out 127.0.0.1:14560 --out 127.0.0.1:14551 --sitl 127.0.0.1:5511 --non-interactive` → `slam_toolbox` → static `map→odom` TF publisher → RViz. Terminal 1: `source /opt/ros/humble/setup.bash && source /home/raytheon/ardu_ws/install/setup.bash && ros2 launch ardupilot_gz_bringup iris_nadir_r1_rover_my_world.launch.py`. Terminal 2: `python3 /home/raytheon/Documents/raytheon-avc-project/UV/ROS2/noGPSMission.py Red --no-gps --auto-center`.
4. **Cube colors:** `my_world.sdf` contains exactly red, blue, black and yellow 146 mm cubes (`cube_red`, `cube_blue`, `cube_black`, `cube_yellow`). `cube_relay.py` accepts Red/Yellow/Blue/White/Black; there is no green cube in the world, so figures showing white/green need explanation (White is accepted by the detector but not present in the world). Figure 3–5 content could not be checked here because the available tool cannot inspect image pixels.
5. **Vision config:** Real file `/home/raytheon/Documents/raytheon-avc-project/code/vision/vision_config.py`; compatibility stub `/home/raytheon/Documents/raytheon-avc-project/code/camera/vision_config.py`; config `/home/raytheon/Documents/raytheon-avc-project/config/vision.yaml`. `AVC_VEHICLE` selects `UAV`/`UGV`/`default` (currently unset in the shell; code defaults to `default`); `AVC_VISION_CONFIG` can override the YAML path. YAML: weights `models/dice_v4.pt`, imgsz 640, confidence UAV 0.40 / UGV 0.30 / default 0.50, confirm 0.80 in 3 of 5 frames, die size 0.1524 m, camera profiles `realsense_d435i` (69°), `c920` (70.4°), `webcam` (70°), detector backend `yolo`. The ROS relay scripts use their own color thresholds, not this YOLO config.
6. **Screenshots:** Five candidate images were copied to `sim_setup_manual/screenshots/`: `cubes.jpg` (1500×1493) and four PNG screenshots dated 2026-11-09, 2026-11-10, 2026-11-28 (21:49 and 22:42). Content could not be inspected by this tool; map them to Figures 3–5 and keep your existing captions/references manually.
7. **Author/sponsor/hardware:** Git author in the project repo is `Colby Poag <colby.poag@gmail.com>`; sponsor/organization could not be confirmed from the environment. Hardware: Dell Latitude 5521 (DMI), 11th Gen Intel Core i7-11850H (16 logical CPUs), 15 GiB RAM, Intel TigerLake-H UHD Graphics plus NVIDIA TU117M GeForce MX450; Ubuntu 22.04.5 LTS, kernel 6.8.0-149-generic. The hostname `raytheon-VirtualBox` is a leftover name; `systemd-detect-virt` reports no virtualization.
8. **README correction applied:** the OS line now says bare-metal Dell Latitude 5521, not VM/VirtualBox; the "VM load" notes were changed to "host CPU load".

## 8. Captured verification artifacts

| Path | Contents |
|---|---|
| `patches/ardupilot_gz.patch` | Tracked diffs plus new launch/bridge/config/RViz/world files for `ardupilot_gz`. |
| `patches/ardupilot_gazebo.patch` | Tracked diffs plus new params, `iris_nadir` model files, and `worlds/test.sdf`. |
| `patches/ardupilot_sitl_models.patch` | Tracked diff for `Gazebo/models/r1_rover/model.sdf`. |
| `reports/git-status.txt` | Final `git status --short --untracked-files=all` for all relevant repos (pycache excluded). |
| `reports/commits.txt` | HEAD commit, date and subject for each repo. |
| `reports/installed-packages.txt` | dpkg/pip package inventory and tool versions. |
| `reports/build.log` | `colcon build --packages-select ardupilot_gazebo ardupilot_sitl_models ardupilot_gz_bringup ardupilot_gz_gazebo`; 4 packages finished, exit 0. |
| `reports/runtime-launch.log` | Raw output of the final headless combined launch. |
| `reports/verification.txt` | Final runtime check: topic rates, camera image stats, TF chains, SLAM map, and `VISO_TYPE=3.0` reads from both SITL instances. |
| `reports/manifest.txt` | Full file list of this manual. |
| `scripts/verify_runtime.py` | Re-runnable ROS 2 check for camera/scan/map/TF. `/map` is subscribed with transient-local QoS and sensor topics use sensor-data QoS. |
| `scripts/read_param.py` | Re-runnable MAVLink parameter reader (`python3 scripts/read_param.py 5762 VISO_TYPE`). |

Final headless verification completed on 2026-11-29: `/camera/image` ~20 Hz, `/r1_rover/camera/image` ~10 Hz, `/r1_rover/scan` ~6.6 Hz; R1 image frame `r1_rover/camera_link` at `(0.300, 0, 0.170)` relative to `r1_rover/base_link`; SLAM map `59x14` at `0.05 m`; both `map -> r1_rover/base_link` and `map -> base_link` resolve. All launch/SITL/Gazebo/RViz processes were stopped afterward.
