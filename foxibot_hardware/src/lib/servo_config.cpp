// Copyright 2026 Gabriel Cekici
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.


#include "foxibot_hardware/servo_config.hpp"

#include <cmath>
#include <cstdint>
#include <optional>

#include "foxibot_common/types.hpp"
#include "foxibot_math/angles.hpp"

namespace foxibot::hardware {
std::uint8_t toServoId(foxibot::LegId leg, foxibot::JointId joint) {
  std::uint8_t leg_id = static_cast<std::uint8_t>(leg);
  std::uint8_t joint_id = static_cast<std::uint8_t>(joint);

  std::uint8_t servo_id = static_cast<std::uint8_t>(leg_id * foxibot::kJointsPerLeg + joint_id);

  return servo_id;
}
std::optional<std::int16_t> toCentidegrees(const ServoConfig & config, double angle_rad) {
  if (!foxibot::math::isWithinLimits(angle_rad, config.min_rad, config.max_rad)) {
    return std::nullopt;
  }
  double angle_servo_deg = config.zero_deg + config.direction * foxibot::math::radToDeg(angle_rad);
  double centidegrees = angle_servo_deg * 100;
  if (centidegrees < 0.0 || centidegrees > 18000.0) {
    return std::nullopt;
  }

  return static_cast<std::int16_t>(std::lround(centidegrees));
}
}  // namespace foxibot::hardware
