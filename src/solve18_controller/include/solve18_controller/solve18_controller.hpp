#pragma once

#include <array>

#include "controller_interface/controller_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "std_msgs/msg/string.hpp"

namespace solve18_controller
{

class Solve18Controller final : public controller_interface::ControllerInterface
{
public:
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  void on_solution(std_msgs::msg::String::ConstSharedPtr message);

  double pusher_position_1_layer_m_ = 0.0;
  double pusher_position_2_layers_m_ = 0.0;
  double pusher_position_3_layers_m_ = 0.0;
  double pusher_position_4_layers_m_ = 0.0;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr solution_subscription_;
};

}  // namespace solve18_controller
