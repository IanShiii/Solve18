#pragma once

#include <algorithm>
#include <array>
#include <string>
#include <string_view>

namespace solve18_controller
{
namespace moves
{

inline constexpr std::string_view faces = "URFDLB";

inline bool is_valid(std::string_view move)
{
  static constexpr std::array<std::string_view, 36> valid_moves = {
    "U", "U'", "U2", "Uw", "Uw'", "Uw2",
    "R", "R'", "R2", "Rw", "Rw'", "Rw2",
    "F", "F'", "F2", "Fw", "Fw'", "Fw2",
    "D", "D'", "D2", "Dw", "Dw'", "Dw2",
    "L", "L'", "L2", "Lw", "Lw'", "Lw2",
    "B", "B'", "B2", "Bw", "Bw'", "Bw2"};
  return std::find(valid_moves.begin(), valid_moves.end(), move) != valid_moves.end();
}

inline int quarter_turns(std::string_view move)
{
  return move.back() == '2' ? 2 : (move.back() == '\'' ? -1 : 1);
}

// Complementary turns rotate the cube's reference frame about the rotator.
// Each cycle lists the physical sides traversed by a clockwise quarter turn.
inline void update_orientation(std::string & sides, std::string_view move)
{
  std::string_view cycle;
  switch (move.front()) {
    case 'L':
      cycle = "UBDF";
      break;
    case 'D':
      cycle = "FLBR";
      break;
    case 'B':
      cycle = "URDL";
      break;
    default:
      return;
  }

  const auto steps = (quarter_turns(move) + 4) % 4;
  for (char & side : sides) {
    const auto index = cycle.find(side);
    if (index != std::string_view::npos) {
      side = cycle[(index + steps) % 4];
    }
  }
}

}  // namespace moves
}  // namespace solve18_controller
