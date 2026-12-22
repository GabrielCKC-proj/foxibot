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


#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "foxibot_common/types.hpp"

namespace foxibot::hardware {

inline constexpr std::size_t kServoCount = 12;

/// Servo settings
struct ServoConfig {
  double min_rad;    ///< Lower joint limit, in radians
  double max_rad;    ///< Upper joint limit, in radians
  double zero_deg;   ///< Servo angle when the joint is at 0, in degrees
  double direction;  ///< +1.0 or -1.0, depending on the servo mounting
};

using ServoConfigs = std::array<ServoConfig, kServoCount>;

/// Returns the PCA9685 channel (0 to 11) of a joint.
std::uint8_t toServoId(foxibot::LegId leg, foxibot::JointId joint);

/// Converts a joint angle to a servo angle, in centidegrees.
/// Returns nullopt if the angle is out of range.
std::optional<std::int16_t> toCentidegrees(const ServoConfig & config, double angle_rad);

}  // namespace foxibot::hardware
