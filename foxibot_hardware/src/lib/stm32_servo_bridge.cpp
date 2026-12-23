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


#include "foxibot_hardware/stm32_servo_bridge.hpp"

#include <cstdint>

#include "foxibot_hardware/servo_config.hpp"
#include "foxibot_protocol/framing.hpp"
#include "foxibot_protocol/messages.hpp"

namespace foxibot::hardware {
Stm32ServoBridge::Stm32ServoBridge(SerialInterface & serial, const ServoConfigs & configs)
    : serial_(serial), configs_(configs) {}

bool Stm32ServoBridge::setAngle(std::uint8_t servo_id, double angle_rad) {
  if (servo_id >= kServoCount || !state_.armed || !arm_requested_) {
    return false;
  }
  const auto angle_centidegree = toCentidegrees(configs_[servo_id], angle_rad);
  if (angle_centidegree == std::nullopt) {
    return false;
  } else {
    targets_[servo_id] = angle_centidegree;
  }
  return targets_[servo_id].has_value();
}

bool Stm32ServoBridge::setEnabled(bool enabled) {
  if (!enabled) {
    stopMotion_();
    return true;
  } else {
    if (state_.link != LinkState::ONLINE || state_.fault) {
      return false;
    }
    arm_requested_ = true;
    return true;
  }
}

/// Reads incoming data and updates the state.
void Stm32ServoBridge::read(TimePoint now) {
  std::uint8_t buffer[64]{};
  foxibot::protocol::StatusV1 msg{};
  std::size_t count = 0;
  while ((count = serial_.read(buffer, sizeof(buffer))) > 0) {
    for (std::size_t i = 0; i < count; i++) {
      if (decoder_.decoder(buffer[i]) == protocol::DecodeResult::FRAME_READY) {
        if (protocol::deserialize(decoder_.getFrame(), decoder_.getFrameSize(), msg)) {
          onStatus_(msg, now);
        }
      }
    }
  }
  if (last_status_.has_value()) {
    if (state_.link == LinkState::ONLINE && !state_.fault && now - *last_status_ > kStatusTimeout) {
      state_.link = LinkState::LOST;
      state_.armed = false;
      stopMotion_();
    }
  }
}

/// Sends the pending commands. Returns false if they could not be sent
bool Stm32ServoBridge::write(TimePoint now) {
  if (state_.link == LinkState::LOST) {
    return false;
  }

  if (!last_heartbeat_.has_value() || now - *last_heartbeat_ >= kHeartbeatPeriod) {
    if (!sendHeartbeat_()) {
      return false;
    }
    last_heartbeat_ = now;

    if (arm_requested_ != state_.armed) {
      if (!sendArmState_(arm_requested_ ? protocol::ArmState::ARMED
                                        : protocol::ArmState::DISARMED)) {
        return false;
      }
    }
  }
  if (state_.armed) {
    if (!sendTargets_()) {
      return false;
    }
  }
  return true;
}

/// Returns the last known hardware state
const HardwareState & Stm32ServoBridge::state() const { return state_; }

void Stm32ServoBridge::onStatus_(const foxibot::protocol::StatusV1 & status, TimePoint now) {
  HardwareState last_state;
  last_status_ = now;

  if (state_.link == LinkState::WAITING) {
    state_.link = LinkState::ONLINE;
  }

  state_.crc_error_count = status.crc_error_count;
  state_.protocol_error_count = status.protocol_error_count;
  if (status.watchdog_state == protocol::WatchdogState::FAULT) {
    state_.fault = true;
  }

  last_state.armed = state_.armed;
  state_.armed = status.arm_state == protocol::ArmState::ARMED && !state_.fault &&
                 state_.link == LinkState::ONLINE;

  if ((last_state.armed == true && !state_.armed) || state_.fault) {
    stopMotion_();
  }
}

void Stm32ServoBridge::stopMotion_() {
  arm_requested_ = false;
  targets_.fill(std::nullopt);
}

bool Stm32ServoBridge::sendHeartbeat_() {
  std::uint8_t buffer[6]{};
  if (foxibot::protocol::encodeFrame(foxibot::protocol::MessageType::HEARTBEAT,
                                     foxibot::protocol::HEARTBEAT_VERSION, nullptr, 0, buffer,
                                     sizeof(buffer)) == 0) {
    return false;
  }
  return serial_.write(buffer, sizeof(buffer));
}

bool Stm32ServoBridge::sendArmState_(foxibot::protocol::ArmState state) {
  std::uint8_t buffer[8]{};
  foxibot::protocol::ArmStateV1 arm_state;
  arm_state.state = state;
  const std::size_t size = foxibot::protocol::encoder(arm_state, buffer, sizeof(buffer));
  if (size == 0) {
    return false;
  }
  return serial_.write(buffer, size);
}

bool Stm32ServoBridge::sendTargets_() {
  std::uint8_t buffer[10]{};
  foxibot::protocol::ServoCommandV1 cmd;
  for (std::size_t i = 0; i < kServoCount; i++) {
    if (targets_[i].has_value()) {
      cmd.servo_id = static_cast<std::uint8_t>(i);
      cmd.sens = 0;
      cmd.angle = *targets_[i];
      if (foxibot::protocol::encoder(cmd, buffer, sizeof(buffer)) == 0) {
        return false;
      } else {
        serial_.write(buffer, sizeof(buffer));
      }
    }
  }
  return true;
}
}  // namespace foxibot::hardware
