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
| Simulator | **Gazebo Harmonic** (`ros-jazzy-ros-gz`, 8.x) |
| SLAM | **SLAM Toolbox** (`ros-jazzy-slam-toolbox`) |
| Navigation | **Nav2** (`ros-jazzy-navigation2`, `ros-jazzy-nav2-bringup`) |
| Vision | **OpenCV** (`python3-opencv`, `ros-jazzy-cv-bridge`) |
| Containerization (Optional / Reproducible) | **Docker** + **Docker Compose** |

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

# Drive manually to test differential drive and cube pushing
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

---

## 5. Team Git Workflow

- `main`: Stable, buildable baseline.
- `feature/*`: New subsystems (`feature/arena-world`, `feature/robot-urdf`, `feature/slam-nav2`, `feature/vision-fsm`).
- `bugfix/*`: Targeted fixes discovered during testing.
- Always run `git status` before committing, keep `build/`, `install/`, `log/` out of Git via `.gitignore`, and test locally before merging to `main`.
