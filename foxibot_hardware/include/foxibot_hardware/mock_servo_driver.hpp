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

#include <cstdint>

#include "foxibot_hardware/interfaces/servo_interface.hpp"
#include "foxibot_hardware/servo_config.hpp"
namespace foxibot::hardware {

class MockServoDriver : public ServoInterface {
public:
  explicit MockServoDriver(const ServoConfigs & configs);

  /// Stores a target joint angle, in radians. Nothing is sent before write().
  /// Returns false, and changes nothing, if servo_id is invalid, the servos
  /// are not armed, a fault is active, or the angle is out of range.
  bool setAngle(std::uint8_t servo_id, double angle_rad) override;

  /// Requests arming (true) or disarming (false).
  /// Arming is refused if the link is not ONLINE or if a fault is active.
  /// Disarming is always accepted and clears all targets.
  bool setEnabled(bool enabled) override;

  /// Sets the link ONLINE. Arms the servos if requested and no fault is active.
  void read(TimePoint now) override;

  /// Copies the pending targets to the written angles. Returns false on fault.
  bool write(TimePoint now) override;

  /// Returns the current simulated state.
  const HardwareState & state() const override;

  /// Test only: last angle sent by write(), or nullopt if there is none.
  std::optional<double> writtenAngle(std::uint8_t servo_id) const;

  /// Test only: triggers a fault, disarms and clears all targets.
  void simulateFault();

private:
  ServoConfigs configs_;
  HardwareState state_;
  bool arm_requested_ = false;
  std::array<std::optional<double>, kServoCount> targets_{};
  std::array<std::optional<double>, kServoCount> written_{};
};
}  // namespace foxibot::hardware
