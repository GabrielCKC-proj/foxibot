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


#include "foxibot_hardware/mock_servo_driver.hpp"

#include <cstdint>
#include <optional>

namespace foxibot::hardware {

MockServoDriver::MockServoDriver(const ServoConfigs & configs) : configs_(configs) {}
bool MockServoDriver::setAngle(std::uint8_t servo_id, double angle_rad) {
  if (servo_id >= kServoCount || !state_.armed || state_.fault ||
      toCentidegrees(configs_[servo_id], angle_rad) == std::nullopt) {
    return false;
  }
  targets_[servo_id] = angle_rad;
  return true;
}

bool MockServoDriver::setEnabled(bool enabled) {
  if (enabled && (state_.link != LinkState::ONLINE || state_.fault)) {
    return false;
  } else if (enabled) {
    arm_requested_ = true;
    return true;
  }

  arm_requested_ = false;
  targets_.fill(std::nullopt);
  return true;
}

void MockServoDriver::read(TimePoint) {
  state_.link = LinkState::ONLINE;
  state_.armed = arm_requested_ && !state_.fault;
}

bool MockServoDriver::write(TimePoint) {
  if (state_.fault) {
    return false;
  }
  for (std::size_t i = 0; i < kServoCount; i++) {
    if (targets_[i].has_value()) {
      written_[i] = targets_[i];
    }
  }
  return true;
}

const HardwareState & MockServoDriver::state() const { return state_; }

std::optional<double> MockServoDriver::writtenAngle(std::uint8_t servo_id) const {
  if (servo_id >= static_cast<std::uint8_t>(kServoCount)) {
    return std::nullopt;
  }
  return written_[servo_id];
}

void MockServoDriver::simulateFault() {
  state_.fault = true;
  state_.armed = false;
  arm_requested_ = false;
  targets_.fill(std::nullopt);
}
}  // namespace foxibot::hardware
