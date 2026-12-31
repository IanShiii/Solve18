#include "solve18_controller/solve18_controller.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <functional>

#include "moves.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace solve18_controller
{
namespace
{
const std::string push_duration_s_parameter = "push_duration_s";
const std::string retract_duration_s_parameter = "retract_duration_s";
const std::string rotator_duration_s_parameter = "rotator_duration_s";
const std::string one_layer_position_m_parameter = "pusher_positions_m.one_layer";
const std::string two_layers_position_m_parameter = "pusher_positions_m.two_layers";
const std::string three_layers_position_m_parameter = "pusher_positions_m.three_layers";
const std::string four_layers_position_m_parameter = "pusher_positions_m.four_layers";
}  // namespace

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
  const auto node = get_node();
  for (const auto & name : {
      push_duration_s_parameter, retract_duration_s_parameter, rotator_duration_s_parameter,
      one_layer_position_m_parameter, two_layers_position_m_parameter,
      three_layers_position_m_parameter, four_layers_position_m_parameter})
  {
    try {
      if (!node->has_parameter(name)) {
        node->declare_parameter(name, rclcpp::ParameterType::PARAMETER_DOUBLE);
      }
    } catch (const std::exception & error) {
      RCLCPP_ERROR(node->get_logger(), "Cannot declare %s: %s", name.c_str(), error.what());
      return controller_interface::CallbackReturn::ERROR;
    }
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn Solve18Controller::on_configure(
  const rclcpp_lifecycle::State &)
{
  // Read parameters
  try {
    push_duration_s_ = get_node()->get_parameter(push_duration_s_parameter).as_double();
    retract_duration_s_ = get_node()->get_parameter(retract_duration_s_parameter).as_double();
    rotator_duration_s_ = get_node()->get_parameter(rotator_duration_s_parameter).as_double();

    pusher_position_1_layer_m_ =
      get_node()->get_parameter(one_layer_position_m_parameter).as_double();
    pusher_position_2_layers_m_ =
      get_node()->get_parameter(two_layers_position_m_parameter).as_double();
    pusher_position_3_layers_m_ =
      get_node()->get_parameter(three_layers_position_m_parameter).as_double();
    pusher_position_4_layers_m_ =
      get_node()->get_parameter(four_layers_position_m_parameter).as_double();
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_node()->get_logger(), "Required controller parameter error: %s", error.what());
    return controller_interface::CallbackReturn::FAILURE;
  }

  // Validate durations
  for (double duration : {push_duration_s_, rotator_duration_s_, retract_duration_s_}) {
    if (!std::isfinite(duration) || duration <= 0.0) {
      RCLCPP_ERROR(get_node()->get_logger(), "Move durations must be finite and positive.");
      return controller_interface::CallbackReturn::FAILURE;
    }
  }

  // Validate pusher positions
  double previous_m = 0.0;
  for (double depth_m : {
      pusher_position_1_layer_m_, pusher_position_2_layers_m_,
      pusher_position_3_layers_m_, pusher_position_4_layers_m_})
  {
    if (!std::isfinite(depth_m) || depth_m <= previous_m) {
      RCLCPP_ERROR(
        get_node()->get_logger(), "Pusher depths must be finite, positive and increasing.");
      return controller_interface::CallbackReturn::FAILURE;
    }
    previous_m = depth_m;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn Solve18Controller::on_activate(
  const rclcpp_lifecycle::State &)
{
  // Zero all the pushers
  for (size_t i = 3; i < 6; ++i) {
    if (!command_interfaces_[i].set_value(0.0)) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to zero all pusher positions.");
      return controller_interface::CallbackReturn::FAILURE;
    }
  }

  // Create services
  using std::placeholders::_1;
  using std::placeholders::_2;
  execute_service_ = get_node()->create_service<ExecuteSolution>(
    "~/execute", std::bind(&Solve18Controller::on_execute, this, _1, _2));
  cancel_service_ = get_node()->create_service<Trigger>(
    "~/cancel", std::bind(&Solve18Controller::on_cancel, this, _1, _2));

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn Solve18Controller::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  execute_service_.reset();
  cancel_service_.reset();
  std::lock_guard<std::mutex> lock(move_queue_mutex_);
  move_queue_ = {};
  move_phase_ = MovePhase::FINISHED;
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type Solve18Controller::update(
  const rclcpp::Time &, const rclcpp::Duration & period)
{
  using controller_interface::return_type;
  std::unique_lock<std::mutex> lock(move_queue_mutex_, std::try_to_lock);
  if (!lock.owns_lock()) {
    return return_type::OK;
  }

  if (move_phase_ == MovePhase::FINISHED) {
    if (move_queue_.empty()) {
      return return_type::OK;
    }
    current_move_ = move_queue_.front();
    move_queue_.pop();
    move_phase_ = MovePhase::PUSHING;
    phase_elapsed_s_ = 0.0;
    extension_m_ = 0.0;
  }

  auto [pusher, rotator] = get_move_handles(current_move_);
  phase_elapsed_s_ += std::max(0.0, period.seconds());
  // Issue each endpoint before advancing, even if a control cycle runs late.
  switch (move_phase_) {
    case MovePhase::PUSHING: {
        const double progress = std::min(phase_elapsed_s_ / push_duration_s_, 1.0);
        extension_m_ = get_pusher_position_m(current_move_) * progress;
        if (!pusher.set_value(extension_m_)) {
          return return_type::ERROR;
        }
        if (progress == 1.0) {
          const auto angle = rotator.get_optional();
          if (!angle) {
            return return_type::ERROR;
          }
          turn_start_rad_ = *angle;
          turn_delta_rad_ = moves::quarter_turns(current_move_) * M_PI_2;
          move_phase_ = MovePhase::TURNING;
          phase_elapsed_s_ = 0.0;
        }
        break;
      }
    case MovePhase::TURNING: {
        const double progress = std::min(phase_elapsed_s_ / rotator_duration_s_, 1.0);
        if (!rotator.set_value(turn_start_rad_ + progress * turn_delta_rad_)) {
          return return_type::ERROR;
        }
        if (progress == 1.0) {
          move_phase_ = MovePhase::RETRACTING;
          phase_elapsed_s_ = 0.0;
        }
        break;
      }
    case MovePhase::RETRACTING: {
        const double progress = std::min(phase_elapsed_s_ / retract_duration_s_, 1.0);
        if (!pusher.set_value(extension_m_ * (1.0 - progress))) {
          return return_type::ERROR;
        }
        if (progress == 1.0) {
          move_phase_ = MovePhase::FINISHED;
          phase_elapsed_s_ = 0.0;
          current_move_.clear();
        }
        break;
      }
    case MovePhase::FINISHED:
      break;
  }
  return return_type::OK;
}

}  // namespace solve18_controller

PLUGINLIB_EXPORT_CLASS(solve18_controller::Solve18Controller,
  controller_interface::ControllerInterface)
