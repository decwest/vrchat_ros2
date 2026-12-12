#include <array>
#include <cmath>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace vrchat_ros2_control
{
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

// The controller owns body kinematics and odometry. No network I/O in the control loop.
class VRChatSystem final : public hardware_interface::SystemInterface
{
  struct Wheel
  {
    std::string position_key, velocity_key;
    double command = 0.0;
    double velocity = 0.0;
    double position = 0.0;
  };
  std::array<Wheel, 2> wheels_{};
  bool active_ = false;

  void publish_state(const Wheel & wheel)
  {
#ifndef VRCHAT_HUMBLE
    set_state(wheel.position_key, wheel.position);
    set_state(wheel.velocity_key, wheel.velocity);
#else
    (void)wheel;  // The Humble interfaces point to the state fields directly.
#endif
  }

  void stop()
  {
    for (auto & wheel : wheels_) {
      wheel.velocity = wheel.command = 0.0;
#ifndef VRCHAT_HUMBLE
      set_command(wheel.velocity_key, 0.0);
#endif
      publish_state(wheel);
    }
  }

public:
#ifdef VRCHAT_HUMBLE
  using InitParams = hardware_interface::HardwareInfo;
#else
  using InitParams = hardware_interface::HardwareComponentInterfaceParams;
#endif

  CallbackReturn on_init(const InitParams & params) override
  {
    if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS ||
      info_.joints.size() != wheels_.size())
    {
      return CallbackReturn::ERROR;
    }
    for (size_t i = 0; i < wheels_.size(); ++i) {
      const auto & joint = info_.joints[i];
      bool position = false, velocity = false;
      for (const auto & state : joint.state_interfaces) {
        position |= state.name == hardware_interface::HW_IF_POSITION;
        velocity |= state.name == hardware_interface::HW_IF_VELOCITY;
      }
      if (!position || !velocity || joint.state_interfaces.size() != 2 ||
        joint.command_interfaces.size() != 1 ||
        joint.command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY)
      {
        return CallbackReturn::ERROR;
      }
      wheels_[i].position_key = joint.name + "/position";
      wheels_[i].velocity_key = joint.name + "/velocity";
    }
    return CallbackReturn::SUCCESS;
  }

#ifdef VRCHAT_HUMBLE
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override
  {
    std::vector<hardware_interface::StateInterface> result;
    for (size_t i = 0; i < wheels_.size(); ++i) {
      result.emplace_back(info_.joints[i].name, "position", &wheels_[i].position);
      result.emplace_back(info_.joints[i].name, "velocity", &wheels_[i].velocity);
    }
    return result;
  }

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override
  {
    std::vector<hardware_interface::CommandInterface> result;
    for (size_t i = 0; i < wheels_.size(); ++i) {
      result.emplace_back(info_.joints[i].name, "velocity", &wheels_[i].command);
    }
    return result;
  }
#endif

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    active_ = false;
    for (auto & wheel : wheels_) {
      wheel.position = 0.0;
    }
    stop();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    stop();
    active_ = true;
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    active_ = false;
    stop();
    return CallbackReturn::SUCCESS;
  }

  return_type write(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    if (!active_) {
      return return_type::OK;
    }
    for (auto & wheel : wheels_) {
#ifndef VRCHAT_HUMBLE
      wheel.command = get_command(wheel.velocity_key);
#endif
      if (!std::isfinite(wheel.command)) {
        stop();
        return return_type::ERROR;
      }
      wheel.velocity = wheel.command;
    }
    return return_type::OK;
  }

  return_type read(const rclcpp::Time &, const rclcpp::Duration & period) override
  {
    if (active_) {
      const double dt = period.seconds();
      for (auto & wheel : wheels_) {
        if (dt > 0.0) {
          wheel.position += wheel.velocity * dt;
        }
        publish_state(wheel);
      }
    }
    return return_type::OK;
  }
};
}  // namespace vrchat_ros2_control

PLUGINLIB_EXPORT_CLASS(vrchat_ros2_control::VRChatSystem, hardware_interface::SystemInterface)
