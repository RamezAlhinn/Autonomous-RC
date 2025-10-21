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

#include "ros2_control_drive/carlikebot_system.hpp"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace ros2_control_drive
{
  hardware_interface::CallbackReturn CarlikeBotSystemHardware::on_init(
      const hardware_interface::HardwareInfo &info)
  {

    if (
        hardware_interface::SystemInterface::on_init(info) !=
        hardware_interface::CallbackReturn::SUCCESS)
    {
      return hardware_interface::CallbackReturn::ERROR;
    }

    // Check if the number of joints is correct based on the mode of operation
    if (info_.joints.size() != 2)
    {
      RCLCPP_ERROR(
          rclcpp::get_logger("CarlikeBotSystemHardware"),
          "CarlikeBotSystemHardware::on_init() - Failed to initialize, "
          "because the number of joints %ld is not 2.",
          info_.joints.size());
      return hardware_interface::CallbackReturn::ERROR;
    }

    for (const hardware_interface::ComponentInfo &joint : info_.joints)
    {
      bool joint_is_steering = joint.name.find("front") != std::string::npos;

      // Steering joints have a position command interface and a position state interface
      if (joint_is_steering)
      {
        RCLCPP_INFO(
            rclcpp::get_logger("CarlikeBotSystemHardware"), "Joint '%s' is a steering joint.",
            joint.name.c_str());

        if (joint.command_interfaces.size() != 1)
        {
          RCLCPP_FATAL(
              rclcpp::get_logger("CarlikeBotSystemHardware"),
              "Joint '%s' has %zu command interfaces found. 1 expected.", joint.name.c_str(),
              joint.command_interfaces.size());
          return hardware_interface::CallbackReturn::ERROR;
        }

        if (joint.command_interfaces[0].name != hardware_interface::HW_IF_POSITION)
        {
          RCLCPP_FATAL(
              rclcpp::get_logger("CarlikeBotSystemHardware"),
              "Joint '%s' has %s command interface. '%s' expected.", joint.name.c_str(),
              joint.command_interfaces[0].name.c_str(), hardware_interface::HW_IF_POSITION);
          return hardware_interface::CallbackReturn::ERROR;
        }

        if (joint.state_interfaces.size() != 1)
        {
          RCLCPP_FATAL(
              rclcpp::get_logger("CarlikeBotSystemHardware"),
              "Joint '%s' has %zu state interface. 1 expected.", joint.name.c_str(),
              joint.state_interfaces.size());
          return hardware_interface::CallbackReturn::ERROR;
        }

        if (joint.state_interfaces[0].name != hardware_interface::HW_IF_POSITION)
        {
          RCLCPP_FATAL(
              rclcpp::get_logger("CarlikeBotSystemHardware"),
              "Joint '%s' has %s state interface. '%s' expected.", joint.name.c_str(),
              joint.state_interfaces[0].name.c_str(), hardware_interface::HW_IF_POSITION);
          return hardware_interface::CallbackReturn::ERROR;
        }
      }
      else
      {
        RCLCPP_INFO(
            rclcpp::get_logger("CarlikeBotSystemHardware"), "Joint '%s' is a drive joint.",
            joint.name.c_str());
        // Drive joints have a velocity command interface and a velocity state interface
        if (joint.command_interfaces.size() != 1)
        {
          RCLCPP_FATAL(
              rclcpp::get_logger("CarlikeBotSystemHardware"),
              "Joint '%s' has %zu command interfaces found. 1 expected.", joint.name.c_str(),
              joint.command_interfaces.size());
          return hardware_interface::CallbackReturn::ERROR;
        }

        if (joint.command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY)
        {
          RCLCPP_FATAL(
              rclcpp::get_logger("CarlikeBotSystemHardware"),
              "Joint '%s' has %s command interface. '%s' expected.", joint.name.c_str(),
              joint.command_interfaces[0].name.c_str(), hardware_interface::HW_IF_VELOCITY);
          return hardware_interface::CallbackReturn::ERROR;
        }

        if (joint.state_interfaces.size() != 2)
        {
          RCLCPP_FATAL(
              rclcpp::get_logger("CarlikeBotSystemHardware"),
              "Joint '%s' has %zu state interface. 2 expected.", joint.name.c_str(),
              joint.state_interfaces.size());
          return hardware_interface::CallbackReturn::ERROR;
        }

        if (joint.state_interfaces[0].name != hardware_interface::HW_IF_VELOCITY)
        {
          RCLCPP_FATAL(
              rclcpp::get_logger("CarlikeBotSystemHardware"),
              "Joint '%s' has %s state interface. '%s' expected.", joint.name.c_str(),
              joint.state_interfaces[1].name.c_str(), hardware_interface::HW_IF_VELOCITY);
          return hardware_interface::CallbackReturn::ERROR;
        }

        if (joint.state_interfaces[1].name != hardware_interface::HW_IF_POSITION)
        {
          RCLCPP_FATAL(
              rclcpp::get_logger("CarlikeBotSystemHardware"),
              "Joint '%s' has %s state interface. '%s' expected.", joint.name.c_str(),
              joint.state_interfaces[1].name.c_str(), hardware_interface::HW_IF_POSITION);
          return hardware_interface::CallbackReturn::ERROR;
        }
      }
    }

    // // BEGIN: This part here is for exemplary purposes - Please do not copy to your production
    // code
    // hw_start_sec_ = std::stod(info_.hardware_parameters["example_param_hw_start_duration_sec"]);
    // hw_stop_sec_ = std::stod(info_.hardware_parameters["example_param_hw_stop_duration_sec"]);
    // Read configs from .xarco

    drive_cfg_.device_sens = info_.hardware_parameters["drive_port_sens"];
    drive_cfg_.device = info_.hardware_parameters["drive_port"];

    drive_cfg_.baudrate = std::stod(info_.hardware_parameters["drive_baudrate"]);
    drive_cfg_.baudrate_sens = std::stod(info_.hardware_parameters["drive_baudrate_sens"]);

    drive_cfg_.timeout_ms = std::stod(info_.hardware_parameters["drive_timeout_ms"]);
    drive_cfg_.timeout_ms_sens = std::stod(info_.hardware_parameters["drive_timeout_ms_sens"]);

    drive_cfg_.enc_counts_per_rev = std::stod(info_.hardware_parameters["enc_counts_per_rev"]);
    drive_cfg_.drive_scale = std::stod(info_.hardware_parameters["drive_scale"]);
    drive_cfg_.steering_scale = std::stod(info_.hardware_parameters["steering_scale"]);

    // END: This part here is for exemplary purposes - Please do not copy to your production code

    hw_interfaces_["steering"] = Joint("virtual_front_wheel_joint");

    hw_interfaces_["traction"] = Joint("virtual_rear_wheel_joint");

    return hardware_interface::CallbackReturn::SUCCESS;
  }

  std::vector<hardware_interface::StateInterface> CarlikeBotSystemHardware::export_state_interfaces()
  {
    std::vector<hardware_interface::StateInterface> state_interfaces;

    for (auto &joint : hw_interfaces_)
    {
      state_interfaces.emplace_back(hardware_interface::StateInterface(
          joint.second.joint_name, hardware_interface::HW_IF_POSITION, &joint.second.state.position));

      if (joint.first == "traction")
      {
        state_interfaces.emplace_back(hardware_interface::StateInterface(
            joint.second.joint_name, hardware_interface::HW_IF_VELOCITY, &joint.second.state.velocity));
      }
    }

    RCLCPP_INFO(
        rclcpp::get_logger("CarlikeBotSystemHardware"), "Exported %zu state interfaces.",
        state_interfaces.size());

    for (auto s : state_interfaces)
    {
      RCLCPP_INFO(
          rclcpp::get_logger("CarlikeBotSystemHardware"), "Exported state interface '%s'.",
          s.get_name().c_str());
    }

    return state_interfaces;
  }

  std::vector<hardware_interface::CommandInterface>
  CarlikeBotSystemHardware::export_command_interfaces()
  {
    std::vector<hardware_interface::CommandInterface> command_interfaces;

    for (auto &joint : hw_interfaces_)
    {
      if (joint.first == "steering")
      {
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            joint.second.joint_name, hardware_interface::HW_IF_POSITION,
            &joint.second.command.position));
      }
      else if (joint.first == "traction")
      {
        command_interfaces.emplace_back(hardware_interface::CommandInterface(
            joint.second.joint_name, hardware_interface::HW_IF_VELOCITY,
            &joint.second.command.velocity));
      }
    }

    RCLCPP_INFO(
        rclcpp::get_logger("CarlikeBotSystemHardware"), "Exported %zu command interfaces.",
        command_interfaces.size());

    for (auto i = 0u; i < command_interfaces.size(); i++)
    {
      RCLCPP_INFO(
          rclcpp::get_logger("CarlikeBotSystemHardware"), "Exported command interface '%s'.",
          command_interfaces[i].get_name().c_str());
    }

    return command_interfaces;
  }

  hardware_interface::CallbackReturn CarlikeBotSystemHardware::on_activate(
      const rclcpp_lifecycle::State & /*previous_state*/)
  {
    RCLCPP_INFO(rclcpp::get_logger("CarlikeBotSystemHardware"), "Activating ...please wait...");

    // for (auto i = 0; i < hw_start_sec_; i++)
    //{
    //   rclcpp::sleep_for(std::chrono::seconds(1));
    //   RCLCPP_INFO(
    //     rclcpp::get_logger("CarlikeBotSystemHardware"), "%.1f seconds left...", hw_start_sec_ - i);
    // }

    // Initialize communication to arduinos

    drive_.connect(drive_cfg_.device, drive_cfg_.baudrate, drive_cfg_.timeout_ms);

    if (!drive_.connected())
    {
      RCLCPP_FATAL(
          rclcpp::get_logger("CarlikeBotSystemHardware"),
          "Drive Connection not established");
      return hardware_interface::CallbackReturn::ERROR;
    }

    drive_sens_.connect(drive_cfg_.device_sens, drive_cfg_.baudrate_sens, drive_cfg_.timeout_ms_sens);
    if (!drive_sens_.connected())
    {
      RCLCPP_FATAL(
          rclcpp::get_logger("CarlikeBotSystemHardware"),
          "Drive Sens Connection not established");
      return hardware_interface::CallbackReturn::ERROR;
    }

    // Tacho reset
    drive_sens_.request_tacho_reset(left_, right_);
    RCLCPP_INFO(
        rclcpp::get_logger("CarlikeBotSystemHardware"), "Wheel Encoder Value after reset: %i .", left_);

    for (auto &joint : hw_interfaces_)
    {
      joint.second.state.position = 0.0;

      if (joint.first == "traction")
      {
        joint.second.state.velocity = 0.0;
        joint.second.command.velocity = 0.0;
      }

      else if (joint.first == "steering")
      {
        joint.second.command.position = 0.0;
      }
    }

    RCLCPP_INFO(rclcpp::get_logger("CarlikeBotSystemHardware"), "Successfully activated!");

    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::CallbackReturn CarlikeBotSystemHardware::on_deactivate(
      const rclcpp_lifecycle::State & /*previous_state*/)
  {
    // BEGIN: This part here is for exemplary purposes - Please do not copy to your production code
    RCLCPP_INFO(rclcpp::get_logger("CarlikeBotSystemHardware"), "Deactivating ...please wait...");

    drive_.disconnect();
    drive_sens_.disconnect();
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::return_type CarlikeBotSystemHardware::read(
      const rclcpp::Time & /*time*/, const rclcpp::Duration &period)
  {
    // BEGIN: This part here is for exemplary purposes - Please do not copy to your production code
    // Leave at it is - steering and velocity is not measured
    // hw_interfaces_["steering"].state.position = hw_interfaces_["steering"].command.position;
    // hw_interfaces_["traction"].state.velocity = hw_interfaces_["traction"].command.velocity;

    // Here arduino comm comes into play
    drive_sens_.request_encoder(left_, right_);

    last_position_ = hw_interfaces_["traction"].state.position;

    // Just average between wheels to get virtual wheel position
    hw_interfaces_["traction"].state.position = 2*M_PI*((double)left_/drive_cfg_.enc_counts_per_rev + (double)right_/drive_cfg_.enc_counts_per_rev)/2;

    RCLCPP_INFO(
        rclcpp::get_logger("CarlikeBotSystemHardware"), "Wheel Encoder Left: %i, Right: %i ", left_, right_);

    // For velocity just calculate speed between two last positions
    hw_interfaces_["traction"].state.velocity = (hw_interfaces_["traction"].state.position - last_position_) / period.seconds();

    // Steering will not be measured - therefore set it to the command position
    // hw_interfaces_["steering"].state.position = (last_steering - drive_cfg_.steering_offset) / drive_cfg_.steering_scale;
    // Calibrate correctly
    hw_interfaces_["steering"].state.position = (static_cast<int>(std::clamp(hw_interfaces_["steering"].command.position * drive_cfg_.steering_scale + 1500, 1095.0, 1810.0)) -1500) / drive_cfg_.steering_scale;
    //hw_interfaces_["steering"].state.position = (static_cast<int>(std::clamp(hw_interfaces_["steering"].command.position, - M_PI/3, M_PI/3)))

    RCLCPP_INFO(
        rclcpp::get_logger("CarlikeBotSystemHardware"), "Got position state: %.2f for joint '%s'.",
        hw_interfaces_["steering"].state.position, hw_interfaces_["steering"].joint_name.c_str());

    RCLCPP_INFO(
        rclcpp::get_logger("CarlikeBotSystemHardware"), "Got position state: %.2f for joint '%s'.",
        hw_interfaces_["traction"].state.position, hw_interfaces_["traction"].joint_name.c_str());

    RCLCPP_INFO(
        rclcpp::get_logger("CarlikeBotSystemHardware"), "Got velocity state: %.2f for joint '%s'.",
        hw_interfaces_["traction"].state.velocity, hw_interfaces_["traction"].joint_name.c_str());

    // END: This part here is for exemplary purposes - Please do not copy to your production code

    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type ros2_control_drive ::CarlikeBotSystemHardware::write(
      const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
  {
    // TODO capture missing responsiveness of Arduino at the beginnin of the transmission
    // Here arduino comm comes into play - Set traction velocity
    int traction_command = static_cast<int>(std::clamp(std::clamp(hw_interfaces_["traction"].command.velocity,-4.0,4.0) * drive_cfg_.drive_scale + 1500.0, 1100.0, 1900.0));
    drive_.request_traction(traction_command);
    RCLCPP_INFO(
        rclcpp::get_logger("CarlikeBotSystemHardware"), "Sending velocity to Traction %i'.", traction_command);
    // Set steering position - is in radians - first calculate steering position in degree - then scale and calculate offset.
    int steering_command = static_cast<int>(std::clamp(hw_interfaces_["steering"].command.position * drive_cfg_.steering_scale + 1500, 1095.0, 1810.0));
    drive_.request_steering(steering_command, last_steering);

    RCLCPP_INFO(rclcpp::get_logger("CarlikeBotSystemHardware"), "sending steering command %i for joint %s",
                steering_command,
                hw_interfaces_["steering"].joint_name.c_str());

    RCLCPP_INFO(
        rclcpp::get_logger("CarlikeBotSystemHardware"), "Got position command: %.2f for joint '%s'.",
        hw_interfaces_["steering"].command.position, hw_interfaces_["steering"].joint_name.c_str());

    RCLCPP_INFO(
        rclcpp::get_logger("CarlikeBotSystemHardware"), "Got velocity command: %.2f for joint '%s'.",
        hw_interfaces_["traction"].command.velocity, hw_interfaces_["traction"].joint_name.c_str());

    // END: This part here is for exemplary purposes - Please do not copy to your production code

    return hardware_interface::return_type::OK;
  }

} // namespace ros2_control_drive

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
    ros2_control_drive::CarlikeBotSystemHardware, hardware_interface::SystemInterface)
