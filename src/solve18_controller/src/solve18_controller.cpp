#include "solve18_controller/solve18_controller.hpp"

#include <cmath>

#include "pluginlib/class_list_macros.hpp"

namespace solve18_controller
{
namespace
{
std::string one_layer_position_m_parameter = "pusher_positions_m.one_layer";
std::string two_layers_position_m_parameter = "pusher_positions_m.two_layers";
std::string three_layers_position_m_parameter = "pusher_positions_m.three_layers";
std::string four_layers_position_m_parameter = "pusher_positions_m.four_layers";
} // namespace

controller_interface::InterfaceConfiguration
Solve18Controller::command_interface_configuration() const
{
  return {
    controller_interface::interface_configuration_type::INDIVIDUAL,
    {
      "rotator_R_joint/position", "rotator_U_joint/position", "rotator_F_joint/position",
      "pusher_L_joint/position", "pusher_D_joint/position", "pusher_B_joint/position"
    }
  };
}

controller_interface::InterfaceConfiguration
Solve18Controller::state_interface_configuration() const
{
  return {controller_interface::interface_configuration_type::NONE, {}};
}

controller_interface::CallbackReturn Solve18Controller::on_init()
{
  auto_declare<double>(one_layer_position_m_parameter, 0.0);
  auto_declare<double>(two_layers_position_m_parameter, 0.0);
  auto_declare<double>(three_layers_position_m_parameter, 0.0);
  auto_declare<double>(four_layers_position_m_parameter, 0.0);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn Solve18Controller::on_configure(
  const rclcpp_lifecycle::State &)
{
  pusher_position_1_layer_m_ =
    get_node()->get_parameter(one_layer_position_m_parameter).as_double();
  pusher_position_2_layers_m_ =
    get_node()->get_parameter(two_layers_position_m_parameter).as_double();
  pusher_position_3_layers_m_ =
    get_node()->get_parameter(three_layers_position_m_parameter).as_double();
  pusher_position_4_layers_m_ =
    get_node()->get_parameter(four_layers_position_m_parameter).as_double();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn Solve18Controller::on_activate(
  const rclcpp_lifecycle::State &)
{
  solution_subscription_ = get_node()->create_subscription<std_msgs::msg::String>(
    "/solutions",
    rclcpp::QoS(1),
    [this](std_msgs::msg::String::ConstSharedPtr message) {on_solution(message);});
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn Solve18Controller::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  solution_subscription_.reset();
  return controller_interface::CallbackReturn::SUCCESS;
}

void Solve18Controller::on_solution(std_msgs::msg::String::ConstSharedPtr message)
{
  // TODO: Validate the complete sequence and hand the plan to the update loop.
  RCLCPP_INFO(get_node()->get_logger(), "Received moves: %s", message->data.c_str());
}

controller_interface::return_type Solve18Controller::update(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  // TODO: Advance the confirmed plan and write position targets to command_interfaces_.
  return controller_interface::return_type::OK;
}

}  // namespace solve18_controller

PLUGINLIB_EXPORT_CLASS(solve18_controller::Solve18Controller,
  controller_interface::ControllerInterface)
