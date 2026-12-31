#pragma once

#include <mutex>
#include <queue>
#include <string>
#include <string_view>

#include "controller_interface/controller_interface.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "solve18_interfaces/srv/execute_solution.hpp"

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
  using ExecuteSolution = solve18_interfaces::srv::ExecuteSolution;
  using Trigger = std_srvs::srv::Trigger;

  enum class MovePhase
  {
    PUSHING,
    TURNING,
    RETRACTING,
    FINISHED
  };

  struct MoveHandles
  {
    hardware_interface::LoanedCommandInterface & pusher;
    hardware_interface::LoanedCommandInterface & rotator;
  };

  MoveHandles get_move_handles(std::string_view move);
  double get_pusher_position_m(std::string_view move) const;

  void on_execute(
    ExecuteSolution::Request::SharedPtr request,
    ExecuteSolution::Response::SharedPtr response);
  void on_cancel(Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response);

  std::string current_move_ = "";
  double phase_elapsed_s_ = 0.0;
  double extension_m_ = 0.0;
  double turn_start_rad_ = 0.0;
  double turn_delta_rad_ = 0.0;
  MovePhase move_phase_ = MovePhase::FINISHED;

  std::mutex move_queue_mutex_;
  std::queue<std::string> move_queue_;

  double push_duration_s_{};
  double retract_duration_s_{};
  double rotator_duration_s_{};

  double pusher_position_1_layer_m_{};
  double pusher_position_2_layers_m_{};
  double pusher_position_3_layers_m_{};
  double pusher_position_4_layers_m_{};

  rclcpp::Service<ExecuteSolution>::SharedPtr execute_service_;
  rclcpp::Service<Trigger>::SharedPtr cancel_service_;
};

}  // namespace solve18_controller
