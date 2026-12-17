#pragma once
#include <algorithm>
#include <cmath>

namespace trace
{
enum class Phase {Align, Approach, FinalYaw};
struct Drive
{
  double forward = 0;
  double turn = 0;
};

inline Drive terminal_command(
  Phase & phase, double distance, double bearing_error, double yaw_error, double speed)
{
  if (distance <= .040) {
    phase = Phase::FinalYaw;
  } else if (phase == Phase::FinalYaw && distance > .065) {
    phase = Phase::Align;
  }
  if (phase == Phase::Align && std::abs(bearing_error) <= .12) {
    phase = Phase::Approach;
  } else if (phase == Phase::Approach && std::abs(bearing_error) > .28) {
    phase = Phase::Align;
  }
  auto turn = [](double error) {
      return std::copysign(std::clamp(std::abs(error) * .8, .105, .15), error);
    };
  if (phase == Phase::FinalYaw) {
    // The goal checker accepts 5.5 cm, so holding forward motion at zero from 4.0 cm up to the
    // 6.5 cm hysteresis bound left the chassis turning in place at 5-6 cm with no way to close
    // the gap: 120 s of rocking at P2B. Keep creeping until the acceptance radius is inside.
    const double creep = distance > .048 ?
      std::min(speed, std::clamp((distance-.040) * .28, .026, .038)) : 0.0;
    return {creep, std::abs(yaw_error) > .070 ? turn(yaw_error) : 0.0};
  }
  if (phase == Phase::Align) {
    return {0, turn(bearing_error)};
  }
  return {std::min(speed, std::clamp(distance * .28, .026, .038)),
    std::clamp(bearing_error * .46, -.095, .095)};
}
}
