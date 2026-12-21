#include "solve18_hardware/solve18_hardware.hpp"

#include "pluginlib/class_list_macros.hpp"

namespace solve18_hardware
{

hardware_interface::CallbackReturn Solve18Hardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  return hardware_interface::SystemInterface::on_init(params);
}

hardware_interface::CallbackReturn Solve18Hardware::on_configure(
  const rclcpp_lifecycle::State &)
{
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Solve18Hardware::on_activate(
  const rclcpp_lifecycle::State &)
{
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Solve18Hardware::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Solve18Hardware::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Solve18Hardware::on_shutdown(
  const rclcpp_lifecycle::State &)
{
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Solve18Hardware::on_error(
  const rclcpp_lifecycle::State &)
{
  return hardware_interface::CallbackReturn::SUCCESS;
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

}  // namespace solve18_hardware

PLUGINLIB_EXPORT_CLASS(solve18_hardware::Solve18Hardware, hardware_interface::SystemInterface)
