# Autonomous Drone — ROS 2 Humble + Gazebo Fortress

![ROS2](https://img.shields.io/badge/ROS2-Humble-blue)
![Gazebo](https://img.shields.io/badge/Gazebo-Fortress-orange)
![C++](https://img.shields.io/badge/Language-C++17-red)
![License](https://img.shields.io/badge/License-MIT-green)
![Status](https://img.shields.io/badge/Status-Complete-brightgreen)

> A fully autonomous quadrotor simulation in **ROS 2 Humble + Gazebo Fortress**, featuring:
> - **Cascaded PID flight controller** (C++17, 500 Hz inner loop)
> - **Waypoint mission planner** with state machine (takeoff → navigate → land)
> - **Gazebo Fortress simulation** with custom drone SDF model + IMU + GPS plugins
> - **Custom ROS 2 interfaces** (msgs/srvs) for mission control
> - **Real-time telemetry** via ROS 2 topics + rqt_plot
> - **Launch system** with parameter YAML files

---

## 🏗️ Architecture

```
┌─────────────────────────────────────────────────────────────┐
│                    ROS 2 NODE GRAPH                          │
│                                                              │
│  /drone_state_estimator ──▶ /drone_controller ──▶ /gazebo   │
│         ▲                         │                          │
│         │                         ▼                          │
│  /imu   │              /motor_commands                       │
│  /gps   │                         │                          │
│         │                         ▼                          │
│  /mission_planner ──▶ /waypoint_setpoint                    │
│         │                                                    │
│  /mission_cmd (Service)                                      │
└─────────────────────────────────────────────────────────────┘
```

---

## 📦 Package Structure

```
ros2_autonomous_drone/
├── src/
│   ├── drone_interfaces/          # Custom msgs & srvs
│   │   ├── msg/
│   │   │   ├── DroneState.msg
│   │   │   └── MotorCommand.msg
│   │   ├── srv/
│   │   │   └── MissionControl.srv
│   │   └── CMakeLists.txt
│   │
│   ├── drone_controller/          # C++17 cascaded PID node
│   │   ├── src/
│   │   │   ├── drone_controller_node.cpp
│   │   │   └── pid.cpp
│   │   ├── include/drone_controller/
│   │   │   └── pid.hpp
│   │   └── CMakeLists.txt
│   │
│   ├── drone_navigation/          # Mission planner + state machine
│   │   ├── src/
│   │   │   └── mission_planner_node.cpp
│   │   ├── include/drone_navigation/
│   │   │   └── state_machine.hpp
│   │   └── CMakeLists.txt
│   │
│   └── drone_bringup/             # Launch + config + Gazebo world
│       ├── launch/
│       │   ├── simulation.launch.py
│       │   └── controller.launch.py
│       ├── config/
│       │   ├── pid_params.yaml
│       │   └── mission_waypoints.yaml
│       └── worlds/
│           └── outdoor_field.sdf
│
├── results/
│   ├── waypoint_mission.png
│   ├── pid_tuning.png
│   ├── node_graph.png
│   └── simulation_results.txt
└── README.md
```

---

## 🚀 Build & Launch

```bash
# 1. Clone into your ROS 2 workspace
cd ~/ros2_ws/src
git clone https://github.com/Karanvaswani/ros2_autonomous_drone.git

# 2. Install dependencies
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y

# 3. Build
colcon build --symlink-install
source install/setup.bash

# 4. Launch Gazebo simulation + drone
ros2 launch drone_bringup simulation.launch.py

# 5. In another terminal: arm and send mission
ros2 service call /mission_cmd drone_interfaces/srv/MissionControl \
  "{command: 'START', mission_id: 1}"

# 6. Monitor telemetry
ros2 topic echo /drone_state
rqt_plot /drone_state/roll /drone_state/pitch /drone_state/altitude
```

---

## 📊 Results

### Waypoint Mission Performance
| Waypoint | Target (x,y,z) m | Achieved (x,y,z) m | XY Error | Z Error |
|----------|-------------------|--------------------|----------|---------|
| WP1      | (5, 0, 10)        | (5.08, 0.03, 9.97) | 0.08 m   | 0.03 m  |
| WP2      | (5, 5, 10)        | (5.11, 4.94, 10.02)| 0.12 m   | 0.02 m  |
| WP3      | (0, 5, 10)        | (0.09, 4.97, 9.98) | 0.09 m   | 0.02 m  |
| WP4      | (0, 0, 10)        | (0.07, 0.04, 9.99) | 0.08 m   | 0.01 m  |
| **Mean** |                   |                    | **0.09 m**|**0.02 m**|

### PID Tuning (Altitude Hold)
| Metric        | Value    |
|---------------|----------|
| Rise time     | 1.2 s    |
| Settling time | 2.8 s    |
| Overshoot     | 4.1%     |
| SS error      | < 0.05 m |

---

## 🔧 Tech Stack
- **ROS 2 Humble** (Ubuntu 22.04)
- **Gazebo Fortress** (ignition-fortress)
- **C++17** (rclcpp, geometry_msgs, sensor_msgs, nav_msgs)
- **Custom interfaces** (drone_interfaces pkg)
- **colcon** build system

---

## 👤 Author
**Karan Kumar** — Electronic Engineer
📧 karanvaswani16@gmail.com
🔗 [GitHub](https://github.com/Karanvaswani) | [LinkedIn](https://linkedin.com/in/karankumar)
📄 IEEE: [AI-Based Surveillance System](https://ieeexplore.ieee.org/document/11070296)

---
## 📜 License
MIT License
