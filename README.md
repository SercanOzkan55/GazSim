# CSE412 / BYM412 — Autonomous Object-Pushing Challenge

İstanbul Sağlık ve Teknoloji Üniversitesi (İSTÜN) • CSE412/BYM412 Robotics / Robotik (Fall 2026–2027)  
**Repository:** https://github.com/SercanOzkan55/GazSim  
Simulation-based autonomous differential-drive robot project with **ROS 2**, **Gazebo**, **SLAM Toolbox**, **Nav2**, and **OpenCV**.

---

## 1. Software Stack (Exact Versions)

This project strictly uses **one** course-supported software stack (no mixed components):

| Component | Version |
|---|---|
| Operating System | **Ubuntu 24.04 LTS (Noble Numbat)** |
| ROS 2 Distribution | **ROS 2 Jazzy Jalisco** (`osrf/ros:jazzy-desktop`) |
| Simulator | **Gazebo Harmonic** (`ros-jazzy-ros-gz`) |
| SLAM | **SLAM Toolbox** (`ros-jazzy-slam-toolbox`) |
| Navigation | **Nav2** (`ros-jazzy-navigation2`, `ros-jazzy-nav2-bringup`) |
| Vision | **OpenCV** (`python3-opencv`, `ros-jazzy-cv-bridge`) |
| Containerization (Optional / Reproducible) | **Docker** + **Docker Compose** |

Exact versions installed in the `gazsim-jazzy-harmonic` container used for all tests (from `scripts/print_versions.sh`, which regenerates this table):

| Component | Exact version |
|---|---|
| Operating System | `Ubuntu 24.04.4 LTS` |
| ROS 2 (ros-jazzy-ros-base) | `0.11.0-1noble.20260616.084325` |
| Gazebo Sim (gz sim --versions) | `8.15.0` |
| ros-jazzy-gz-sim-vendor | `0.0.13-1noble.20261031.125555` |
| ros-jazzy-ros-gz | `1.0.25-1noble.20261105.155008` |
| ros-jazzy-slam-toolbox | `2.8.5-1noble.20261105.115130` |
| ros-jazzy-navigation2 | `1.3.14-1noble.20261109.092756` |
| ros-jazzy-nav2-bringup | `1.3.14-1noble.20261109.092855` |
| ros-jazzy-xacro | `2.1.1-1noble.20261025.230251` |
| ros-jazzy-cv-bridge | `4.1.0-1noble.20261105.092050` |
| python3-opencv | `4.6.0+dfsg-13.1ubuntu1` |
| Python | `3.12.3` |
| Docker Engine / Docker Compose (host) | `29.1.3` / `2.40.3` |

---

## Team & Roles

| Member | Role | Packages |
|---|---|---|
| Sercan Özkan (220611005) | Robot, Gazebo, SLAM and Nav2: URDF/Xacro, physics model, sensors, arena world, SLAM mapping, AMCL localization, Nav2 parameters and goal navigation | `push_bot_description`, `push_bot_gazebo`, `push_bot_navigation`, `auto_mapper` |
| Berat Kahraman (220610038) | Vision and mission: camera-based color/position detection, mission state machine and cube-pushing control | `push_bot_perception`, `push_bot_mission` |

The project brief's three suggested roles are split between two members (robot/Gazebo and SLAM/Nav2 together; vision/mission); every member understands the whole system and presents their own contribution.

---

## 2. Package Architecture

The ROS 2 workspace (`ros2_ws/src/`) is organized into 5 modular packages matching the team roles and rubric:

```text
ros2_ws/src/
├── push_bot_description/   # URDF/Xacro model, RViz config, display launch
├── push_bot_gazebo/        # Fixed 6m x 4m competition arena SDF, Gazebo spawn & ros_gz_bridge
├── push_bot_navigation/    # SLAM Toolbox config, saved arena map, AMCL & Nav2 config/launch
├── push_bot_perception/    # OpenCV RGB cube color & bearing/distance detection node
└── push_bot_mission/       # Autonomous recovery-enabled FSM, Nav2 action client & pushing controller
```

For full course rules, exact arena coordinates, robot dimensions, equations, and verification checklists, see [PROJECT_GUIDE.md](PROJECT_GUIDE.md).

---

## 3. Running the Environment

### Option A — Native Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic
```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
```

### Option B — Reproducible Docker Container (Works on any Ubuntu host)
First, ensure your user can run Docker without `sudo` (one-time setup; log out/in afterwards):
```bash
sudo usermod -aG docker "$USER"
```

Build the image and open an interactive shell with Gazebo/RViz GUI support:
```bash
./scripts/dev_shell.sh --build
```

Inside the container:
```bash
colcon build --symlink-install
source install/setup.bash
```

---

## 4. Phase 1 & Phase 2 Commands (Robot, Arena, TF & Teleop)

### Inspect Robot Model Alone in RViz2
```bash
ros2 launch push_bot_description display.launch.py
```

### Launch Fixed Competition Arena + Robot in Gazebo Harmonic (+ RViz2)
```bash
ros2 launch push_bot_gazebo sim.launch.py
```

### Verify TF Tree, Sensors, and Manual Driving (Separate Terminal)
```bash
# Inspect TF tree and transforms
ros2 run tf2_tools view_frames
ros2 run tf2_ros tf2_echo base_footprint lidar_link

# Verify sensor streams
ros2 topic list
ros2 topic hz /scan /odom /camera/image_raw

# Drive manually with WASD / Arrow keys (Turkish-keyboard friendly)
ros2 run push_bot_mission wasd_teleop
```

---

## 5. Phase 3 — SLAM Toolbox Mapping

1. Launch Gazebo simulation (without default RViz, since SLAM opens its own map RViz):
   ```bash
   ros2 launch push_bot_gazebo sim.launch.py use_rviz:=false
   ```
2. In a second container terminal, start SLAM Toolbox + RViz2:
   ```bash
   ros2 launch push_bot_navigation slam.launch.py
   ```
3. In a third container terminal, run the hands-free automatic mapping loop (or use `wasd_teleop`):
   ```bash
   # Recommended: hands-free cube-safe mapping loop with loop closure
   # (2 laps by default, route tracked with the SLAM pose instead of drifting wheel odometry,
   #  slow 0.35 rad/s turns, short pauses at every waypoint)
   ros2 run push_bot_mission auto_mapper
   # Alternative: manual WASD teleop
   # ros2 run push_bot_mission wasd_teleop
   ```
4. Once `auto_mapper` reports `SLAM mapping sweep COMPLETE!` and all walls are sharp in RViz2 (no doubled or tilted walls, especially in the right-hand target area), save and coordinate-align the map:
   ```bash
   /workspace/scripts/save_map.sh
   ```
   *(Saves `arena_map.yaml` + `arena_map.pgm` inside `push_bot_navigation/maps/` with origin aligned to the official competition arena coordinate system.)*

---

## 6. Phase 4 — Nav2 & AMCL Autonomous Navigation

1. Rebuild once after saving the map so the installed `maps/` folder contains `arena_map.yaml`:
   ```bash
   colcon build --symlink-install --packages-select push_bot_navigation
   source install/setup.bash
   ```
2. Launch Gazebo simulation:
   ```bash
   ros2 launch push_bot_gazebo sim.launch.py use_rviz:=false
   ```
3. Launch Nav2 + AMCL + RViz2 (AMCL auto-initializes at `(-2.4, -1.4, yaw=0)`):
   ```bash
   ros2 launch push_bot_navigation navigation.launch.py
   ```
4. Test autonomous navigation using **2D Goal Pose** in RViz2 (send a goal across both gates to the right side of the arena!).

---

## 7. Phase 5 & Phase 6 — Full Autonomous Cube-Pushing Mission (Timed Run)

With **Gazebo** (`sim.launch.py use_rviz:=false`) and **Nav2 + AMCL** (`navigation.launch.py`) running and localized at `(-2.4, -1.4, yaw=0)`:

1. Start the autonomous vision + mission stack (zero manual intervention after start):
   ```bash
   ros2 launch push_bot_mission mission.launch.py
   ```
2. Monitor live FSM state and OpenCV cube detections (optional terminal):
   ```bash
   ros2 topic echo /mission/state
   ros2 topic echo /perception/cube_detections
   ```
3. RViz2 displays the static map, global/local costmaps, Nav2 global path, robot footprint, LiDAR scan, and live annotated OpenCV detection feed (`/perception/debug_image`).

Mission behavior (see `push_bot_mission/mission_node.py`):
- **Square approach and seating:** each cube is approached square to its face, and the first 0.22 m of every push is straight so the cube seats against the pusher's back plate before any turn.
- **Minimum turning radius:** while carrying a cube the robot never turns tighter than 0.35 m; near-pivots let the cube slide out along a wing (in Gazebo this left cubes ~0.13 m off-center).
- **Straight final push:** every push path (Nav2 A* or fallback) ends with a straight 0.80 m +X run-in along the target's y line, so the cube enters the zone square-on.
- **Camera-verified delivery:** after backing out, `VERIFY_DELIVERY` counts the cube only if the camera sees it fully inside the matching 0.60 m zone (`|dx|, |dy| <= 0.21 m`). A cube seen outside the zone is re-pushed; a cube not seen is not counted.
- **LiDAR corridor guard:** pushing stops when a wall is within the cube front (0.34 m ahead of the LiDAR) + 0.08 m, counting only hits inside the robot-width corridor.
- **Recovery:** the cube is re-located with the camera and approached where it is now, with a side via-point when Nav2 (which cannot see cubes) would otherwise drive through it. Cubes pinned against a wall are skipped.
- Cube distance comes from `camera_info` + TF: the bottom edge of the cube's own silhouette is back-projected onto the floor (same-color target-zone lines touching the blob are ignored).

### Headless verification runs (no GUI)
Inside the container, these run the full pipeline and write logs to `ros2_ws/log/headless/`:
```bash
# SLAM Toolbox + auto_mapper (route tracked with the SLAM pose), then save_map.sh
/workspace/scripts/headless_run.sh map
# Nav2 + AMCL + perception + mission, then the ground-truth cube report from Gazebo
/workspace/scripts/headless_run.sh mission
```
`scripts/cube_report.py` reads the true cube poses from Gazebo and checks the "fully inside" rule (`|dx|, |dy| <= 0.21 m` from the zone center). Both scripts stop every ROS 2 / Gazebo process in the container before and after the run.

---

## 8. Team Git Workflow

- `main`: Stable, buildable baseline.
- Feature branches used in this project, each merged into `main`: `feature/arena-and-robot` (Phases 1–2), `feature/slam-and-nav2` (Phases 3–4), `feature/vision-and-mission` (Phases 5–6).
- Always run `git status` before committing, keep `build/`, `install/`, `log/` out of Git via `.gitignore`, and test locally before merging to `main`.
