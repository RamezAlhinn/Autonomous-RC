# ros2_control_demo_example_11

   *CarlikeBot*, or ''Carlike Mobile Robot'', is a simple mobile base with bicycle drive.
   The robot has two wheels in the front that steer the robot and two wheels in the back that power the robot forward and backwards. However, since each pair of wheels (steering and traction) are controlled by one interface, a bicycle steering model is used.

Find the documentation in [doc/userdoc.rst](doc/userdoc.rst) or on [control.ros.org](https://control.ros.org/master/doc/ros2_control_demos/example_11/doc/userdoc.html).


Please make sure that the ros2_control_demo_description is available! 

Desired folder structure:

```
your_ws   
|───src
│   │
|   |───model_car_drive
|   |      ....
|   |───ros2_control_demo_description from https://github.com/ros-controls/ros2_control_demos/tree/master/ros2_control_demo_description
|   │      ....

```

Place these folders in your workspace and run afterwards

Go to your workspace:
```

cd ~/your_ws

```
Build your workspace:
```

colcon build --symlink-install

```
Source setup file
```

source install/setup.bash

```
Run the bicycle controller with:

```
ros2 launch ros2_control_drive carlikebot.launch.py remap_odometry_tf:=True
```

Run in another terminal the teleop_twist_keyboard to steer the robot with your keyboard:

```
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=True --remap cmd_vel:=/bicycle_steering_controller/reference
```

To get it working correctly make sure that you have uploaded the firmware to the arduinos (1 x for servo, 1 x for wheel speed sensors). The firmware is located in PATH_TO_YOUR_WS/src/model_car_drive/arduino_firmware and can be flashed with the Arduino IDE.



Infos:

* Visualization can than be afterwards done in RVIZ


Short Introduction to teleop_twist_keyboard:

Key i is linear velocity, u and o are linear + angluar velocities