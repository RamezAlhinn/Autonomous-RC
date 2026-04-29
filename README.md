<div align="center">

# Autonomous RC Car — ROS2 CarlikeBot

> **ROS2-controlled autonomous vehicle with bicycle steering model**

[![ROS2](https://img.shields.io/badge/ROS2-Humble-22314E?style=flat&logo=ros&logoColor=white)]()
[![C++](https://img.shields.io/badge/C++-17-00599C?style=flat&logo=cplusplus&logoColor=white)]()
[![Arduino](https://img.shields.io/badge/Arduino-Firmware-00979D?style=flat&logo=arduino&logoColor=white)]()
[![License](https://img.shields.io/badge/License-Apache%202.0-blue)]()

</div>

A fully integrated ROS2-based autonomous car with custom hardware, real-time control, and bicycle steering kinematics.

---

## 🎯 What This Is

A **Carlike Mobile Robot** — a physical RC car converted into an autonomous vehicle running ROS2. The front wheels steer (servo-controlled), the rear wheels drive (motor-controlled), and the whole system is orchestrated through `ros2_control`.

**Built from the ground up:**
- 🔧 Custom **Arduino firmware** for servo steering & wheel speed sensing
- 🧠 **ros2_control** hardware interface for real-time actuation
- 🗺️ **Bicycle steering model** for accurate kinematics
- 📡 **teleop_twist_keyboard** for manual control
- 🖥️ **RVIZ visualization** for state monitoring

---

## 🚀 Getting Started

### Prerequisites

- ROS2 Humble workspace
- Arduino IDE (for firmware upload)
- Two Arduino boards: 1× servo controller, 1× wheel speed sensor

### Setup

```bash
# 1. Clone into your workspace
cd ~/your_ws/src

# 2. Install the ros2_control demo description
git clone https://github.com/ros-controls/ros2_control_demos.git
# → Copy ros2_control_demo_description into your src/

# 3. Build
cd ~/your_ws
colcon build --symlink-install
source install/setup.bash

# 4. Upload Arduino firmware
# Open arduino_firmware/ in Arduino IDE → flash to boards
```

### Run

```bash
# Launch the controller
ros2 launch ros2_control_drive carlikebot.launch.py remap_odometry_tf:=True

# In another terminal — drive it!
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -p stamped:=True \
  --remap cmd_vel:=/bicycle_steering_controller/reference
```

---

## 🏗️ Structure

```
├── arduino_firmware/    # Custom firmware for servo & sensors
├── bringup/             # Launch files
├── description/         # URDF / robot description
├── hardware/            # ros2_control hardware interface
├── doc/                 # User documentation
├── test/                # Tests
└── ros2_control_drive.xml  # Controller configuration
```

---

## 🔧 Hardware

- **Steering**: Servo-controlled front axle (Arduino)
- **Drive**: Rear wheel motor (Arduino-controlled)
- **Sensors**: Wheel speed encoders
- **Comms**: Serial → ROS2 bridge

---

## 📌 Highlights

- **End-to-end**: From firmware → ROS2 controller → teleoperation
- **Real hardware**: Not just simulation — a physical RC car
- **Production-grade**: Uses `ros2_control` framework (industry standard)
- **Customizable**: Swap controllers, add sensors, integrate autonomy

---

## 📜 License

Apache 2.0
