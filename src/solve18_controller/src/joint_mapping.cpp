#include "solve18_controller/solve18_controller.hpp"

#include <stdexcept>

namespace solve18_controller
{

Solve18Controller::MoveHandles Solve18Controller::get_move_handles(std::string_view move)
{
  switch (move.at(0)) {
    case 'R':
    case 'L':
      return MoveHandles{command_interfaces_[3], command_interfaces_[0]};
    case 'U':
    case 'D':
      return MoveHandles{command_interfaces_[4], command_interfaces_[1]};
    case 'F':
    case 'B':
      return MoveHandles{command_interfaces_[5], command_interfaces_[2]};
    default:
      throw std::logic_error("Unexpected move face.");
  }
}

double Solve18Controller::get_pusher_position_m(std::string_view move) const
{
  const bool wide = move.size() > 1 && move[1] == 'w';
  switch (move.at(0)) {
    case 'R':
    case 'U':
    case 'F':
      return wide ? pusher_position_2_layers_m_ : pusher_position_1_layer_m_;
    case 'L':
    case 'D':
    case 'B':
      return wide ? pusher_position_3_layers_m_ : pusher_position_4_layers_m_;
    default:
      throw std::logic_error("Unexpected move face.");
  }
}

}  // namespace solve18_controller
