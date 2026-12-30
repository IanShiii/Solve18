#include "solve18_controller/solve18_controller.hpp"

#include <sstream>
#include <string_view>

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
      "rotator_1_joint/position", "rotator_2_joint/position", "rotator_3_joint/position",
      "pusher_1_joint/position", "pusher_2_joint/position", "pusher_3_joint/position"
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

  using std::placeholders::_1;
  using std::placeholders::_2;

  execute_service_ = get_node()->create_service<ExecuteSolution>(
    "~/execute", std::bind(&Solve18Controller::on_execute, this, _1, _2));
  cancel_service_ = get_node()->create_service<Trigger>(
    "~/cancel", std::bind(&Solve18Controller::on_cancel, this, _1, _2));

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn Solve18Controller::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  execute_service_.reset();
  cancel_service_.reset();
  move_queue_ = {};
  return controller_interface::CallbackReturn::SUCCESS;
}

void Solve18Controller::on_execute(
  ExecuteSolution::Request::SharedPtr request, ExecuteSolution::Response::SharedPtr response)
{
  response->success = false;
  if (!move_queue_.empty()) {
    response->message = "A solution is already queued.";
    return;
  }

  std::istringstream solution(request->solution);
  std::string move;
  while (solution >> move) {
    move_queue_.push(move);
  }

  pusher_1_face_ = request->pusher_1_face;
  pusher_2_face_ = request->pusher_2_face;
  pusher_3_face_ = request->pusher_3_face;

  response->success = true;
  response->message = move_queue_.empty() ? "No moves required." : "Solution queued.";
}

void Solve18Controller::on_cancel(
  Trigger::Request::SharedPtr,
  Trigger::Response::SharedPtr response)
{
  if (move_queue_.empty()) {
    response->message = "No moves to cancel.";
    response->success = false;
    return;
  } else {
    move_queue_ = {};
    response->message = "Moves Canceled";
    response->success = true;
  }
}

controller_interface::return_type Solve18Controller::update(
  const rclcpp::Time &, const rclcpp::Duration & period)
{
  (void)period;
  return controller_interface::return_type::OK;
}

}  // namespace solve18_controller

PLUGINLIB_EXPORT_CLASS(solve18_controller::Solve18Controller,
  controller_interface::ControllerInterface)
