// Copyright 2021 ros2_control Development Team
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef ROS2_CONTROL_DRIVE__CARLIKEBOT_SYSTEM_HPP_
#define ROS2_CONTROL_DRIVE__CARLIKEBOT_SYSTEM_HPP_

#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>
#include <math.h>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "ros2_control_drive/arduino_comms.hpp"
#include "ros2_control_drive/visibility_control.h"

namespace ros2_control_drive
{
// Wheel speed sensor, EDIT THIS
struct Config
{
  std::string device_sens = "";
  std::string device = "";
  int baudrate_sens = 0;
  int baudrate = 0;
  int timeout_ms = 2000;
  int timeout_ms_sens = 2000;
  int enc_counts_per_rev = 0;
  double drive_scale = 0;
  double steering_offset=0;
  double steering_scale=0;
};

// UNkHOWN, Check it out
struct JointValue
{
  double position{0.0};
  double velocity{0.0};
  double effort{0.0};
};

struct Joint
{
  explicit Joint(const std::string & name) : joint_name(name)
  {
    state = JointValue();
    command = JointValue();
  }

  Joint() = default;

  std::string joint_name;
  JointValue state;
  JointValue command;
};
class CarlikeBotSystemHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(CarlikeBotSystemHardware);

  ROS2_CONTROL_DRIVE_PUBLIC
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  ROS2_CONTROL_DRIVE_PUBLIC
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  ROS2_CONTROL_DRIVE_PUBLIC
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  ROS2_CONTROL_DRIVE_PUBLIC
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  ROS2_CONTROL_DRIVE_PUBLIC
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  ROS2_CONTROL_DRIVE_PUBLIC
  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  ROS2_CONTROL_DRIVE_PUBLIC
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  // Parameters for the CarlikeBot simulation
  //double hw_start_sec_;
  //double hw_stop_sec_;

  // Define Arduino connection
  ArduinoComms drive_;
  ArduinoComms drive_sens_;

  // Define values for left and right wheel
  int left_;
  int right_;
  double last_position_;

  // Define value for last steering command
  int last_steering;

  // Define steering positions and traction velocities
  double min_steering{-60.0}; // MUST EDIT
  double max_steering{60.0};  // MUST EDIT

  double min_traction{-10.0}; // MUST EDIT
  double max_traction{10.0};  // MUST EDIT


  // Define strros2_control_demo_example_11uct to store communication settings
  Config drive_cfg_;

  // std::vector<std::tuple<std::string, double, double>>
  //   hw_interfaces_;  // name of joint, state, command
  std::map<std::string, Joint> hw_interfaces_;
};

}  // namespace ros2_control_drive

#endif  // ROS2_CONTROL_DRIVE__CARLIKEBOT_SYSTEM_HPP_
