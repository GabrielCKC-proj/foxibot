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
#include <chrono>
#include <cstdint>
#include <optional>

#include "foxibot_hardware/interfaces/serial_interface.hpp"
#include "foxibot_hardware/interfaces/servo_interface.hpp"
#include "foxibot_hardware/servo_config.hpp"
#include "foxibot_protocol/framing.hpp"
#include "foxibot_protocol/messages.hpp"

namespace foxibot::hardware {
inline constexpr std::chrono::milliseconds kHeartbeatPeriod{200};
inline constexpr std::chrono::milliseconds kStatusTimeout{1000};

class Stm32ServoBridge : public ServoInterface {
public:
  Stm32ServoBridge(SerialInterface & serial, const ServoConfigs & configs);

  bool setAngle(std::uint8_t servo_id, double angle_rad) override;
  bool setEnabled(bool enabled) override;

  /// Reads incoming data and updates the state.
  void read(TimePoint now) override;

  /// Sends the pending commands. Returns false if they could not be sent
  bool write(TimePoint now) override;

  /// Returns the last known hardware state
  const HardwareState & state() const override;

private:
  void onStatus_(const foxibot::protocol::StatusV1 & status, TimePoint now);
  void stopMotion_();
  bool sendHeartbeat_();
  bool sendArmState_(foxibot::protocol::ArmState state);
  bool sendTargets_();

  SerialInterface & serial_;
  ServoConfigs configs_;
  foxibot::protocol::DecoderFrame decoder_;
  HardwareState state_;
  bool arm_requested_ = false;
  std::optional<TimePoint> last_heartbeat_{};
  std::optional<TimePoint> last_status_{};
  std::array<std::optional<std::int16_t>, kServoCount> targets_;
};
}  // namespace foxibot::hardware
