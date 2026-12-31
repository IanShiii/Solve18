#include "solve18_controller/solve18_controller.hpp"

#include <sstream>

#include "lifecycle_msgs/msg/state.hpp"
#include "moves.hpp"

namespace solve18_controller
{

void Solve18Controller::on_execute(
  ExecuteSolution::Request::SharedPtr request, ExecuteSolution::Response::SharedPtr response)
{
  response->success = false;
  std::lock_guard<std::mutex> lock(move_queue_mutex_);
  if (get_lifecycle_id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    response->message = "Controller is inactive.";
    return;
  }
  if (!move_queue_.empty() || move_phase_ != MovePhase::FINISHED) {
    response->message = "A solution is already in progress.";
    return;
  }

  std::string sides(moves::faces);
  std::istringstream solution(request->solution);
  std::string move;
  while (solution >> move) {
    if (!moves::is_valid(move)) {
      move_queue_ = {};
      response->message = "Invalid move: " + move;
      return;
    }
    move.front() = sides[moves::faces.find(move.front())];
    moves::update_orientation(sides, move);
    move_queue_.push(move);
  }

  response->success = true;
  response->message = move_queue_.empty() ? "No moves required." : "Solution queued.";
}

void Solve18Controller::on_cancel(
  Trigger::Request::SharedPtr,
  Trigger::Response::SharedPtr response)
{
  std::lock_guard<std::mutex> lock(move_queue_mutex_);
  if (get_lifecycle_id() != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
    response->success = false;
    response->message = "Controller is inactive.";
    return;
  }
  if (move_queue_.empty() && move_phase_ == MovePhase::FINISHED) {
    response->message = "No moves to cancel.";
    response->success = false;
    return;
  }

  // Always finish current move.
  move_queue_ = {};
  response->message = "Queued moves canceled.";
  response->success = true;
}

}  // namespace solve18_controller
