#pragma once

#include <cstdint>
#include <string>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_component_interface_params.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace solve18_hardware
{

class Solve18Hardware final : public hardware_interface::SystemInterface
{
public:
  ~Solve18Hardware() override;
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_error(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

private:
  struct Motor
  {
    std::string joint_name;
    int step_pin = -1;
    int dir_pin = -1;
    bool invert_direction = false;
    double pulses_per_unit = 0.0;
    int64_t scheduled_steps = 0;
  };

  hardware_interface::CallbackReturn acquire_gpio();
  hardware_interface::CallbackReturn release_gpio();

  hardware_interface::CallbackReturn set_enabled(bool enabled);

  int motor_steps_per_rev_ = 0;
  int microsteps_ = 0;
  double pusher_travel_per_rev_m_ = 0.0;

  int chip_handle_ = -1;
  int enable_pin_ = -1;

  Motor rotator_R_{{"rotator_R_joint"}};
  Motor rotator_U_{{"rotator_U_joint"}};
  Motor rotator_F_{{"rotator_F_joint"}};

  Motor pusher_L_{{"pusher_L_joint"}};
  Motor pusher_D_{{"pusher_D_joint"}};
  Motor pusher_B_{{"pusher_B_joint"}};
};

}  // namespace solve18_hardware
