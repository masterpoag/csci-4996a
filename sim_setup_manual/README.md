# ArduPilot + Gazebo Sim + ROS 2 + SLAM Toolbox: Setup Manual

Raytheon Autonomous Vehicle Challenge (AVC) simulation for CSCI 4996A: Senior Project.
A simulated ArduCopter UAV and ArduRover UGV run in Gazebo Sim, controlled from Python over MAVLink.

- **Repository:** https://github.com/masterpoag/csci-4996a
- **This folder:** https://github.com/masterpoag/csci-4996a/tree/master/sim_setup_manual
- **Author:** Colby Poag (colby.poag@gmail.com)

This document records the exact configuration of the working environment (captured from `/home/raytheon`, initial capture 2026-11-27, refreshed 2026-11-29): the versions, the modified files, the install script, and how to run and verify the simulation. For step-by-step instructions written for a first-time user, see the User Manual.

## Quick start

On a machine that already has everything installed (Section 1):

```bash
# 1) Copy the project configuration into place and rebuild the ardupilot_* packages
cd ~/Documents/raytheon-avc-project/sim_setup_manual
./apply_config.sh --dry-run     # preview only
./apply_config.sh               # real install

# 2) Terminal 1: simulation (Gazebo, both SITL vehicles, bridges, SLAM, RViz)
source /opt/ros/humble/setup.bash
source ~/ardu_ws/install/setup.bash
ros2 launch ardupilot_gz_bringup iris_nadir_r1_rover_my_world.launch.py

# 3) Terminal 2: mission (press Enter when prompted)
source /opt/ros/humble/setup.bash
source ~/ardu_ws/install/setup.bash
cd ~/Documents/raytheon-avc-project/UV/ROS2
python3 noGPSMission.py Red --no-gps --auto-center
```

## 1. Environment

| Item | Value |
|---|---|
| OS | Ubuntu 22.04.5 LTS, kernel 6.8.0-149-generic. Bare-metal Dell Latitude 5521 laptop, **not a virtual machine** (the hostname `raytheon-VirtualBox` is a leftover name; `systemd-detect-virt` reports no virtualization). A VirtualBox VM was tried and did not work. |
| User account | **Must be named `raytheon`.** `apply_config.sh` and the launch files use fixed paths under `/home/raytheon`. |
| Hardware | 11th Gen Intel Core i7-11850H (8 cores / 16 threads), 16 GB RAM, Intel UHD Graphics + NVIDIA GeForce MX450 |
| Disk | The complete install uses just under 60 GB. Allow at least 80 GB free. |
| ROS 2 | Humble Hawksbill, `ROS_DISTRO=humble`, `ROS_VERSION=2` |
| Gazebo | Gazebo Sim Harmonic, `gz sim` 8.15.0 (`gz-harmonic` 1.0.0) |
| ros_gz | `ros-humble-ros-gz*` 0.244.26 (Humble branch) |
| Python | 3.10.12 |
| pip | 26.2.1 (user site) |
| ArduPilot | `/home/raytheon/ardu_ws/src/ardupilot`, branch `master`, commit `3e2234d2b3` |
| ardupilot_gz | commit `8df4dc1` (+ local edits) |
| ardupilot_gazebo | commit `cc0290d` (+ local edits) |
| ardupilot_sitl_models | commit `d5d6017` (+ local edits) |

**ROS 2 Humble with Gazebo Harmonic.** Humble's default ROS-repo pairing is Fortress. Humble with Harmonic is a supported non-default pairing: this project uses `ros-humble-ros-gz*` 0.244.26 with Gazebo Sim Harmonic 8.15.0 from `packages.osrfoundation.org`. OSRF also publishes `ros-humble-ros-gzharmonic` for this pairing. The installed bridge was verified live with Harmonic topics (`/clock`, TF, cameras, lidar).

### Key installed packages (apt/ros)

ROS 2 / Gazebo / sim:
- `ros-humble-desktop` (standard Humble install)
- `ros-humble-ros-gz`, `ros-humble-ros-gz-sim`, `ros-humble-ros-gz-bridge`, `ros-humble-ros-gz-image`, `ros-humble-ros-gz-interfaces`
- `ros-humble-slam-toolbox` (installed and launched, but **not used by the mission**)
- `ros-humble-nav2-*`, `ros-humble-nav2-bringup` (installed; the Nav2 TB3 Gazebo Classic demo is not usable without `gazebo_ros`/`gzserver`)
- `ros-humble-rviz2`
- `ros-humble-robot-state-publisher`, `ros-humble-tf2-ros`, `ros-humble-tf2-tools`
- `ros-humble-topic-tools` (used by the launch; relay available)
- `ros-humble-mavros`, `ros-humble-mavros-msgs`, `ros-humble-mavros-extras`
- `ros-humble-micro-ros-msgs`
- `ros-humble-cv-bridge`, `ros-humble-image-transport*`
- `gz-harmonic`, `gz-sim8-cli`, `gz-tools2`, `gz-launch7-cli`, `gz-transport13-cli`

Python/system:
- `python3-numpy`, `python3-opencv`, `python3-yaml`, `python3-matplotlib` (`code/camera/basic.py` imports matplotlib at startup)
- `pymavlink==2.4.50` (pip, user install)
- `mavproxy.py` at `~/.local/bin/mavproxy.py`
- Optional: `ultralytics`, only for the YOLO modes of `camera_viewer.py`, which this project does not use

### Install baseline

After the ROS 2 Humble and Gazebo Harmonic apt repositories are configured (see the User Manual, Sections 2.3 and 2.4):

```bash
sudo apt install ros-humble-desktop ros-humble-ros-gz ros-humble-slam-toolbox \
  ros-humble-nav2-bringup ros-humble-rviz2 ros-humble-robot-state-publisher \
  ros-humble-tf2-ros ros-humble-tf2-tools ros-humble-topic-tools \
  ros-humble-mavros ros-humble-mavros-extras ros-humble-cv-bridge \
  python3-opencv python3-numpy python3-yaml python3-matplotlib python3-pip gz-harmonic
pip3 install --user pymavlink==2.4.50 MAVProxy
```

To capture your current exact package list:

```bash
dpkg -l | grep -E '^ii\s+(ros-humble-|gz-|python3-(pymavlink|opencv|numpy|yaml))'
pip3 show pymavlink
```

## 2. Getting the code

```bash
# ROS 2 workspace and upstream repositories
mkdir -p ~/ardu_ws/src && cd ~/ardu_ws/src
git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git
git clone https://github.com/ArduPilot/ardupilot_gz.git
git clone https://github.com/ArduPilot/ardupilot_gazebo.git
git clone https://github.com/ArduPilot/SITL_Models.git ardupilot_sitl_models
(cd ardupilot && git checkout 3e2234d2b3 && git submodule update --init --recursive)
(cd ardupilot_gz && git checkout 8df4dc1)
(cd ardupilot_gazebo && git checkout cc0290d)
(cd ardupilot_sitl_models && git checkout d5d6017)
~/ardu_ws/src/ardupilot/Tools/environment_install/install-prereqs-ubuntu.sh -y   # then log out and back in

# Project code and this setup bundle
mkdir -p ~/Documents && cd ~/Documents
git clone https://github.com/masterpoag/csci-4996a.git raytheon-avc-project
```

Cloning into `raytheon-avc-project` places the mission scripts at `~/Documents/raytheon-avc-project/UV/ROS2/` and this folder at `~/Documents/raytheon-avc-project/sim_setup_manual/`.

## 3. Layout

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
  UV/ROS2/noGPSMission.py                # TF/ExternalNav no-GPS cube mission (main mission)
  UV/ROS2/rover.py                       # ArduRover MAVLink controller
  code/logger.py
  code/camera/basic.py                   # color detection tools used by camera_viewer
  code/vision/vision_config.py
  code/camera/vision_config.py           # compatibility stub
  config/vision.yaml
  sim_setup_manual/                      # this folder
    apply_config.sh                      # installs the files in files/
    files/                               # modified files, mirroring absolute paths
    patches/  reports/  scripts/  screenshots/
```

`UV/ROS2/cube_relay copy 2.py` is no longer in the source tree. An archived copy is kept under `files/`.

Build (from the workspace root):

```bash
source /opt/ros/humble/setup.bash
cd /home/raytheon/ardu_ws
colcon build --packages-select ardupilot_gazebo ardupilot_sitl_models ardupilot_gz_bringup ardupilot_gz_gazebo
source install/setup.bash
```

## 4. Configuration changes (exact files in `files/`)

The `files/` directory mirrors absolute paths (for example `files/home/raytheon/ardu_ws/...`). `apply_config.sh` installs them.

### 4.1 ArduPilot Gazebo model/params (`ardupilot_gazebo`)

| File | Purpose |
|---|---|
| `ardu_ws/src/ardupilot_gazebo/config/gazebo-iris-gimbal.parm` | Adds `VISO_TYPE 3` (MAVLink ODOMETRY, initialized at boot) and gentle GUIDED motion: `LOIT_SPEED_MS/ACC_MAX_M/BRK_ACC_M/BRK_JRK_M=0.15`, `RTL_SPEED_MS=0.15`, `WP_ACC/WP_ACC_CNR=0.05`, `WP_ACC_Z=0.3`. |
| `ardu_ws/src/ardupilot_gazebo/config/rover-externalnav.parm` | Rover: `VISO_TYPE 3` and `EK3_SRC2_POSXY/VELXY/POSZ/VELZ/YAW=6` (EXTNAV). Included via `rover_defaults` in the combined launch. |
| `ardu_ws/src/ardupilot_gazebo/models/iris_nadir/model.sdf` | Fixed nadir RGB camera (640x480, R8G8B8, 30 Hz, hfov 1.2, optical axis rotated down). Restores LiftDrag/ApplyJointForce plugins. |

### 4.2 SITL models (`ardupilot_sitl_models`)

| File | Purpose |
|---|---|
| `ardu_ws/src/ardupilot_sitl_models/Gazebo/models/r1_rover/model.sdf` | Adds a 180° front `gpu_lidar` (`r1_rover/lidar`, 10 Hz, 0.1-12 m, pose `0.32 0 0.05`, `gz_frame_id=base_link`) and a front camera (`camera_link` at `0.30 0 0.17`, 640x480, 15 Hz, `optical_frame_id=camera_link`). 180° avoids chassis self-hits at cube height. |

### 4.3 ROS 2 bringup (`ardupilot_gz_bringup`, `ardupilot_gz_gazebo`)

| File | Purpose |
|---|---|
| `.../launch/iris_nadir_r1_rover_my_world.launch.py` | Main combined launch: iris + r1_rover + SLAM + RViz. Iris yaw 0.0, `slam:=true` default. Adds a static TF `map->odom` to connect the drone odom tree to the SLAM map tree. Passes `use_sim_time` to RViz. |
| `.../launch/iris_nadir_my_world.launch.py` | Iris-only nadir world launch. |
| `.../launch/slam_wildthumper_playpen.launch.py` | Wildthumper playpen + SLAM Toolbox + RViz (with `use_sim_time`). |
| `.../launch/wildthumper_playpen.launch.py` | Wildthumper playpen (adds `use_sim_time` to RViz). |
| `.../launch/robots/iris_nadir.launch.py` | Iris nadir robot launch helper. |
| `.../launch/robots/r1_rover.launch.py` | R1 robot launch; prefixes `base_link`/`odom`/camera optical frame with `frame_prefix` so the rover TF stays isolated. |
| `.../launch/robots/robot.launch.py` | Generic robot launch: adds `frame_prefix`, `tf_topic`, `tf_static_topic` args; passes the frame prefix to `robot_state_publisher`; relays gz TF to the configured topic. |
| `.../launch/robots/iris_lidar.launch.py` | Keeps `model://` URIs for sdformat_urdf/SDF_PATH resolution (fixes lidar include resolution). |
| `.../config/r1_rover_bridge.yaml` | Bridges odom/joint states/TF/IMU/air pressure, `/r1_rover/lidar` to `scan`, and camera image/camera_info. |
| `.../config/iris_nadir_bridge.yaml` | Iris nadir camera/clock/odom/TF/IMU/mag/navsat/battery bridge. |
| `.../config/slam_toolbox_r1_rover.yaml` | SLAM Toolbox for R1: `odom_frame: r1_rover/odom`, `base_frame: r1_rover/base_link`, `scan_topic: /r1_rover/scan`, `mode: mapping`, `map_frame: map`, sim time. |
| `.../config/slam_toolbox_wildthumper.yaml` | Wildthumper SLAM config. |
| `.../rviz/iris_nadir_r1_rover.rviz` | RViz config: fixed frame `map`; displays for SLAM Map (`/map`), Rover Scan (`/r1_rover/scan`), TF, RobotModel, camera. Odometry TF filter size raised to 200, heavy topic depths set to 1, frame rate 15, to avoid message-filter drops under CPU load. |
| `ardu_ws/src/ardupilot_gz/ardupilot_gz_gazebo/worlds/my_world.sdf` | World with four colored 146 mm cubes (`cube_red`, `cube_blue`, `cube_black`, `cube_yellow`). The black cube is charcoal (`ambient 0.12`, `diffuse 0.22`, `specular 0.2`) so its edges stay visible in shadow. The Sensors plugin `render_engine` must be `ogre2`; `ogre` made `gpu_lidar` return 0.1 m. |

### 4.4 Application scripts (`raytheon-avc-project`)

| File | Purpose |
|---|---|
| `UV/ROS2/noGPSMission.py` | Main mission. Publishes drone and rover ODOMETRY from the shared `map` TF, configures EKF source set 2, finds the target cube with the UAV camera, and guides the rover to it. Tolerates small sim-clock skew in TF stamps. |
| `UV/ROS2/cube_relay.py` | Earlier cube detection/auto-center relay. |
| `UV/ROS2/cube_relay copy 2.py` | Archived ExternalNav relay variant (drone-only). `noGPSMission.py` supersedes it. |
| `UV/ROS2/MAVlink.py` | ArduCopter controller. `configure_external_nav()` sets EKF2 ExternalNav sources; `VISO_TYPE=3` is supplied at boot by `gazebo-iris-gimbal.parm`. |
| `UV/ROS2/rover.py` | ArduRover controller, including ExternalNav and local-frame movement helpers. |
| `UV/ROS2/combined_controller.py` | Console (`vehicles>`) for arming, moving, and holding both vehicles by hand. |
| `UV/ROS2/camera_viewer.py` | Displays a ROS 2 camera topic with OpenCV (modes `view`, `mask`, `edges`; the YOLO modes are not used). |
| `code/logger.py` | Logger used by the UV scripts. |

**Note:** the drone's `map->base_link` transform is ground-truth odometry bridged through the static `map->odom`. It is **not** SLAM-corrected.

## 5. Running

### Main combined sim (iris + r1 rover + SLAM + RViz)

```bash
source /opt/ros/humble/setup.bash
source /home/raytheon/ardu_ws/install/setup.bash
ros2 launch ardupilot_gz_bringup iris_nadir_r1_rover_my_world.launch.py
```

Useful args: `use_gz_sim_gui:=false`, `rviz:=false`, `slam:=false`, `spawn_iris:=false`, `spawn_rover:=false`.

The launch starts everything in this order: Gazebo server, iris `parameter_bridge`, iris `micro_ros_agent` (UDP 2019), `arducopter --instance 0 --sysid 1`, drone `mavproxy.py` (`--master tcp:127.0.0.1:5760 --out 127.0.0.1:14550 --out 127.0.0.1:14551 --sitl 127.0.0.1:5501 --non-interactive`), rover `parameter_bridge`, rover `micro_ros_agent` (UDP 2029), `ardurover --instance 1 --sysid 2`, rover `mavproxy.py` (`--master tcp:127.0.0.1:5770 --out 127.0.0.1:14560 --out 127.0.0.1:14551 --sitl 127.0.0.1:5511 --non-interactive`), `slam_toolbox`, the static `map->odom` publisher, and RViz. You do not start the SITL vehicles yourself.

### No-GPS TF/ExternalNav mission

Run in a second terminal after the launch has finished loading:

```bash
source /opt/ros/humble/setup.bash
source /home/raytheon/ardu_ws/install/setup.bash
cd /home/raytheon/Documents/raytheon-avc-project/UV/ROS2
python3 noGPSMission.py Red --no-gps --auto-center
```

- The color is required: `Red`, `Yellow`, `Blue`, `White`, or `Black`. The world has red, blue, black, and yellow cubes. The chosen cube is the target and the other cubes are obstacles. `White` is the rover's color, used by `--no-gps` to find the rover first; do not use it as the target.
- Press **Enter** when prompted. The script sets `VISO_TYPE`/ExternalNav if needed and then arms and takes off to 5 m. If `VISO_TYPE` was not already 3 it stops and asks you to restart the vehicle.
- Without `--auto-center`, fly the UAV over the highlighted cube yourself and press **h** in the image window once aligned. Press **q** in the image window at any time to cancel.
- Other options: `--search-x M --search-y M` (search rectangle, each up to 10 m), `--record [file.mp4]`, `--topic`, `--rover-camera-topic`, `--drone-connection`, `--rover-connection`, `--rover-system-id`, `--slam-map-frame`, `--slam-drone-frame`, `--slam-rover-frame`, `--rover-camera-horizontal-fov`, `--rover-stop-width-fraction`.
- Defaults: drone TF `map->base_link`, rover TF `map->r1_rover/base_link`, drone `udpin:0.0.0.0:14550`, rover `udpin:0.0.0.0:14560` (`--rover-system-id 2`).
- The script waits up to 60 s for both TF trees, 30 s for each autopilot heartbeat, 20 s for camera topics, 15 s for arming, and 15 s for the cube to appear (and for the white rover with `--no-gps`), and then stops with an error message.

### Verify the simulation

With the simulation running:

```bash
source /opt/ros/humble/setup.bash && source /home/raytheon/ardu_ws/install/setup.bash
python3 ~/Documents/raytheon-avc-project/sim_setup_manual/scripts/verify_runtime.py
ros2 topic hz /camera/image
ros2 topic hz /r1_rover/scan
ros2 topic hz /r1_rover/camera/image
ros2 topic hz /map
ros2 run tf2_ros tf2_echo map r1_rover/base_link
ros2 run tf2_ros tf2_echo map base_link          # drone (ground-truth odom via static map->odom)
```

`verify_runtime.py` listens for about 25 s and prints the rover camera, lidar, SLAM map, and TF status. Any line showing `MISSING` or `FAIL` indicates a problem.

## 6. Applying this configuration on a matching machine

```bash
# 1) Copy files into place (and rebuild the ardupilot_* packages)
cd ~/Documents/raytheon-avc-project/sim_setup_manual
./apply_config.sh --dry-run  # preview only
./apply_config.sh            # real install

# 2) Source the workspace
source /opt/ros/humble/setup.bash
source /home/raytheon/ardu_ws/install/setup.bash
```

`apply_config.sh` copies each file under `files/` to `/` plus its path (so everything lands under `/home/raytheon/`) with `install -D`, preserving the mode. It then runs `colcon build --packages-select ardupilot_gazebo ardupilot_sitl_models ardupilot_gz_bringup ardupilot_gz_gazebo`. `ARDU_WS=/path ./apply_config.sh` changes only where the build runs, not where files are copied, so the user account must be named `raytheon`. Do not run the script with `sudo`.

## 7. Important operational notes

- **One Gazebo server only.** Duplicate `gz sim -s -r ...` causes duplicate `/clock` and broken TF. Check: `pgrep -af "gz sim"`.
- **Do not combine cleanup and launch in one shell command** when using `pkill -f` patterns that can match the launch command line; split them into separate calls.
- **`VISO_TYPE` is boot-time.** It is persisted in `gazebo-iris-gimbal.parm` (drone) and `rover-externalnav.parm` (rover). If it is changed at runtime, relaunch the affected vehicle.
- **Drone TF is not SLAM-corrected.** `map->odom` is static identity; the drone pose is odometry/ground truth. The rover pose is SLAM-corrected (`map->r1_rover/odom`). The mission does not use SLAM.
- **RViz "Message Filter dropping message ... queue is full"** is usually host CPU load, a sim-time mismatch, or display overload. Fixes applied: RViz `use_sim_time=true`, fixed frame `map`, static `map->odom`. If it persists, use `use_gz_sim_gui:=false` or disable heavy RViz displays.
- **Fresh TF listeners can take up to about 60 s** to discover both trees under heavy CPU load. `noGPSMission.py` waits 60 s for fresh drone TF and accepts small negative TF-age skew from sim-clock jitter.
- **`my_world.sdf` render engine must be `ogre2`.** `ogre` caused `gpu_lidar` to return 0.1 m ranges.
- **Dual-vehicle MAVProxy ports:** drone `--out 14550 --out 14551`, rover `--out 14560 --out 14551` (14551 is shared). Direct rover parameter reads work on `tcp:127.0.0.1:5772` or `5773`; `5770` is owned by the MAVProxy link.
- **Parameter reads:** request with 2 heartbeats, then `param_request_list`; a single `param_request_read` can be unreliable. TCP 5760 may be held by MAVProxy. `scripts/read_param.py` does this (`python3 scripts/read_param.py 5762 VISO_TYPE`).
- **ArduCopter GUIDED** is custom mode 4. `WPNAV_SPEED`/`WPNAV_ACCEL` do not exist in 4.6-dev; use `WP_ACC`/`LOIT_*`/`RTL_SPEED_MS`.
- **Vision settings.** `AVC_VEHICLE` (`UAV`, `UGV`, or unset for `default`) and `AVC_VISION_CONFIG` (alternate YAML path) affect only the YOLO configuration in `config/vision.yaml`. The mission scripts use their own color thresholds, so no environment variable needs to be set.

## 8. Captured verification artifacts

| Path | Contents |
|---|---|
| `patches/ardupilot_gz.patch` | Tracked diffs plus new launch/bridge/config/RViz/world files for `ardupilot_gz`. |
| `patches/ardupilot_gazebo.patch` | Tracked diffs plus new params, `iris_nadir` model files, and `worlds/test.sdf`. |
| `patches/ardupilot_sitl_models.patch` | Tracked diff for `Gazebo/models/r1_rover/model.sdf`. |
| `reports/git-status.txt` | Final `git status --short --untracked-files=all` for all relevant repos (pycache excluded). |
| `reports/commits.txt` | HEAD commit, date, and subject for each repo. |
| `reports/installed-packages.txt` | dpkg/pip package inventory and tool versions. |
| `reports/build.log` | `colcon build --packages-select ardupilot_gazebo ardupilot_sitl_models ardupilot_gz_bringup ardupilot_gz_gazebo`; 4 packages finished, exit 0. |
| `reports/runtime-launch.log` | Raw output of the final headless combined launch. |
| `reports/verification.txt` | Final runtime check: topic rates, camera image stats, TF chains, SLAM map, and `VISO_TYPE=3.0` reads from both SITL instances. |
| `reports/manifest.txt` | Full file list of this folder. |
| `scripts/verify_runtime.py` | Re-runnable ROS 2 check for camera/scan/map/TF. `/map` is subscribed with transient-local QoS and sensor topics use sensor-data QoS. |
| `scripts/read_param.py` | Re-runnable MAVLink parameter reader. |
| `screenshots/` | Screenshots used for the User Manual figures. |

Final headless verification (2026-11-29): `/camera/image` about 20 Hz, `/r1_rover/camera/image` about 10 Hz, `/r1_rover/scan` about 6.6 Hz; R1 image frame `r1_rover/camera_link` at `(0.300, 0, 0.170)` relative to `r1_rover/base_link`; SLAM map `59x14` at `0.05 m`; both `map -> r1_rover/base_link` and `map -> base_link` resolve. All launch/SITL/Gazebo/RViz processes were stopped afterward.
