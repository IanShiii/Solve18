#include "solve18_hardware/solve18_hardware.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <string>

#include <lgpio.h>

#include "pluginlib/class_list_macros.hpp"

namespace solve18_hardware
{

using hardware_interface::CallbackReturn;

Solve18Hardware::~Solve18Hardware()
{
  release_gpio();
}

CallbackReturn Solve18Hardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  const auto result = hardware_interface::SystemInterface::on_init(params);
  if (result != CallbackReturn::SUCCESS) {
    return result;
  }

  const auto & info = params.hardware_info;
  const auto & hardware = info.hardware_parameters;
  motor_steps_per_rev_ = std::stoi(hardware.at("motor_steps_per_rev"));
  microsteps_ = std::stoi(hardware.at("microsteps"));
  pusher_travel_per_rev_m_ = std::stod(hardware.at("pusher_travel_per_rev_m"));
  enable_pin_ = std::stoi(hardware.at("enable_pin"));

  if (motor_steps_per_rev_ <= 0 || microsteps_ <= 0 ||
    !std::isfinite(pusher_travel_per_rev_m_) || pusher_travel_per_rev_m_ <= 0)
  {
    RCLCPP_ERROR(get_logger(), "Invalid motor resolution or pusher travel");
    return CallbackReturn::ERROR;
  }

  // Rotator positions are in radians and pusher positions are in meters.
  const double pulses_per_rev = static_cast<double>(motor_steps_per_rev_) * microsteps_;
  for (auto * rotator : {&rotator_R_, &rotator_U_, &rotator_F_}) {
    rotator->pulses_per_unit = pulses_per_rev / (2 * M_PI);
  }
  for (auto * pusher : {&pusher_L_, &pusher_D_, &pusher_B_}) {
    pusher->pulses_per_unit = pulses_per_rev / pusher_travel_per_rev_m_;
  }

  const auto & joints = info.joints;
  for (auto * motor : {&rotator_R_, &rotator_U_, &rotator_F_, &pusher_L_, &pusher_D_, &pusher_B_}) {
    const auto joint = std::find_if(
      joints.begin(), joints.end(),
      [motor](const auto & item) {return item.name == motor->joint_name;});
    if (joint == joints.end()) {
      RCLCPP_ERROR(get_logger(), "Missing joint %s", motor->joint_name.c_str());
      return CallbackReturn::ERROR;
    }

    motor->step_pin = std::stoi(joint->parameters.at("step_pin"));
    motor->dir_pin = std::stoi(joint->parameters.at("dir_pin"));
    motor->invert_direction = joint->parameters.at("invert_direction") == "True";
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn Solve18Hardware::on_configure(const rclcpp_lifecycle::State &)
{
  return acquire_gpio();
}

CallbackReturn Solve18Hardware::on_activate(const rclcpp_lifecycle::State &)
{
  return set_enabled(true);
}

CallbackReturn Solve18Hardware::on_deactivate(const rclcpp_lifecycle::State &)
{
  return set_enabled(false);
}

CallbackReturn Solve18Hardware::on_cleanup(const rclcpp_lifecycle::State &)
{
  return release_gpio();
}

CallbackReturn Solve18Hardware::on_shutdown(const rclcpp_lifecycle::State &)
{
  return release_gpio();
}

CallbackReturn Solve18Hardware::on_error(const rclcpp_lifecycle::State &)
{
  release_gpio();
  // Without homing, we cannot recover a known position after a hardware error.
  return CallbackReturn::ERROR;
}

hardware_interface::return_type Solve18Hardware::read(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type Solve18Hardware::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  return hardware_interface::return_type::OK;
}

CallbackReturn Solve18Hardware::acquire_gpio()
{
  // Collect the shared enable pin and each motor's STEP and DIR pins.
  const auto motors = {&rotator_R_, &rotator_U_, &rotator_F_, &pusher_L_, &pusher_D_, &pusher_B_};
  std::set<int> pins{enable_pin_};
  for (const auto * motor : motors) {
    pins.insert(motor->step_pin);
    pins.insert(motor->dir_pin);
  }

  // A set sorts pins and removes duplicates. Its smallest pin must be nonnegative,
  // and all 13 pins must be distinct.
  if (*pins.begin() < 0 || pins.size() != 1 + 2 * motors.size()) {
    RCLCPP_ERROR(get_logger(), "Assign distinct nonnegative GPIO pins before enabling hardware");
    return CallbackReturn::ERROR;
  }

  // Open gpiochip0 and save the handle for subsequent lgpio calls.
  chip_handle_ = lgGpiochipOpen(0);
  if (chip_handle_ < 0) {
    RCLCPP_ERROR(get_logger(), "Cannot open gpiochip0: %d", chip_handle_);
    return CallbackReturn::ERROR;
  }

  // ENN is active-low. Claim it HIGH first so all drivers stay disabled until on_activate().
  if (lgGpioClaimOutput(chip_handle_, 0, enable_pin_, 1) < 0) {
    RCLCPP_ERROR(get_logger(), "Cannot claim enable GPIO %d", enable_pin_);
    // Close directly because release_gpio() would try to write to the unclaimed enable pin.
    lgGpiochipClose(chip_handle_);
    chip_handle_ = -1;
    return CallbackReturn::ERROR;
  }

  // Start each STEP output LOW. DIR starts LOW unless the motor's direction is inverted.
  for (const auto * motor : motors) {
    if (lgGpioClaimOutput(chip_handle_, 0, motor->step_pin, 0) < 0 ||
      lgGpioClaimOutput(chip_handle_, 0, motor->dir_pin, motor->invert_direction) < 0)
    {
      RCLCPP_ERROR(get_logger(), "Cannot claim GPIO for %s", motor->joint_name.c_str());
      // Release all pins claimed so far if either output fails.
      release_gpio();
      return CallbackReturn::ERROR;
    }
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn Solve18Hardware::release_gpio()
{
  // Cleanup can run before configuration or after a previous release.
  if (chip_handle_ < 0) {
    return CallbackReturn::SUCCESS;
  }

  const auto result = set_enabled(false);
  const int status = lgGpiochipClose(chip_handle_);
  chip_handle_ = -1;
  if (status < 0) {
    RCLCPP_ERROR(get_logger(), "Cannot close GPIO chip: %d", status);
    return CallbackReturn::ERROR;
  }
  return result;
}

CallbackReturn Solve18Hardware::set_enabled(bool enabled)
{
  // ENN is active-low.
  if (lgGpioWrite(chip_handle_, enable_pin_, enabled ? 0 : 1) < 0) {
    RCLCPP_ERROR(
      get_logger(), "Cannot %s drivers on GPIO %d", enabled ? "enable" : "disable", enable_pin_);
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

}  // namespace solve18_hardware

PLUGINLIB_EXPORT_CLASS(solve18_hardware::Solve18Hardware, hardware_interface::SystemInterface)
