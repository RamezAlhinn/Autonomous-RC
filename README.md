# Autonomous RC Car

A physical RC car that drives through ROS 2. Velocity commands go in, and a C++ `ros2_control` hardware interface turns them into servo and motor signals on two Arduino boards, while wheel encoders send odometry back.

```text
 cmd_vel ──► bicycle_steering_controller ──► CarlikeBotSystemHardware (C++)
                        ▲                          │ serial          ▲ serial
                        │                          ▼                 │
                    odometry               Arduino 1            Arduino 2
                                       steering + throttle    wheel encoders
```

## What it does

- **Hardware interface:** converts steering angle and wheel speed into pulse widths, and encoder ticks into wheel position and velocity.
- **Two boards:** actuation and sensing run on separate Arduinos, each on its own serial port.
- **Watchdog:** if no command arrives for 5 seconds, the firmware centres the steering and sets the throttle to neutral.
- **Trim by hand:** a potentiometer on the car corrects the steering centre without reflashing.

### Serial protocol

| Board | Command | Meaning |
|---|---|---|
| Actuation | `s <µs>` | Steering pulse width, 1500 is centred |
| Actuation | `t <µs>` | Throttle pulse width, 1500 is neutral |
| Sensing | `e` | Return left and right encoder ticks |
| Sensing | `r` | Reset the tick counters |

## Run it

You need ROS 2 Humble, `libserial`, the Arduino IDE, and `ros2_control_demo_description` from [ros2_control_demos](https://github.com/ros-controls/ros2_control_demos) in the same workspace.

```bash
# flash the two sketches in arduino_firmware/ first, one per board
colcon build --symlink-install
source install/setup.bash
ros2 launch ros2_control_drive carlikebot.launch.py remap_odometry_tf:=True
```

Drive it from a second terminal:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p stamped:=True --remap cmd_vel:=/bicycle_steering_controller/reference
```

Serial ports and calibration values are set in `description/ros2_control/carlikebot.ros2_control.xacro`.

The `bringup/config` folder also has Nav2 and SLAM Toolbox settings for a car with a laser scanner. The launch file above does not start them.

## Structure

```text
hardware/           ros2_control hardware interface and serial communication (C++)
arduino_firmware/   one sketch per board, plus libraries
bringup/            launch file, controller, Nav2 and SLAM settings
description/        URDF and ros2_control description
test/               URDF and launch tests
```

## Built on

- [ros2_control_demos, example 11](https://github.com/ros-controls/ros2_control_demos/tree/master/example_11) (CarlikeBot): the package structure, URDF and starting point for the hardware interface. The original simulates its hardware; this version talks to a real car.
- [diffdrive_arduino](https://github.com/joshnewans/diffdrive_arduino) by Josh Newans: the pattern for the serial communication class.
- `rc_actuators` and `rc_sensors` in `arduino_firmware/libraries` come from the Audi Autonomous Driving Cup and keep their original license headers.

## License

[Apache 2.0](LICENSE), as in ros2_control_demos. Third-party files keep their own licenses.
