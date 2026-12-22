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

#include <chrono>
#include <cstdint>

namespace foxibot::hardware {

using TimePoint = std::chrono::steady_clock::time_point;

enum class LinkState : std::uint8_t { WAITING, ONLINE, LOST };

struct HardwareState {
  LinkState link = LinkState::WAITING;
  bool armed = false;
  bool fault = false;
  std::uint16_t crc_error_count = 0;
  std::uint8_t protocol_error_count = 0;
};

/// Contract between the robot logic and the servos, real or simulated
/// Call order for each cycle: read(), setAngle(), then write()
class ServoInterface {
public:
  virtual ~ServoInterface() = default;

  /// Stores a target joint angle, in radians. Nothing is sent before write()
  /// Returns false, and changes nothing, if servo_id is invalid, the servos
  /// are not armed, a fault is active, or the angle is out of range
  virtual bool setAngle(std::uint8_t servo_id, double angle_rad) = 0;

  /// Requests arming (true) or disarming (false) of all servos
  /// Arming is only a request: it is effective once state().armed is true
  /// Returns false if arming is refused (link not ONLINE, or fault active)
  /// Disarming is always accepted. Disarming or a fault clears all targets
  virtual bool setEnabled(bool enabled) = 0;

  /// Reads incoming data and updates the state.
  virtual void read(TimePoint now) = 0;

  /// Sends the pending commands. Returns false if they could not be sent
  virtual bool write(TimePoint now) = 0;

  /// Returns the last known hardware state
  virtual const HardwareState & state() const = 0;
};
}  // namespace foxibot::hardware
