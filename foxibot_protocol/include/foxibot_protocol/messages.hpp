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

namespace foxibot::protocol {

enum class MessageType : std::uint8_t {
  SERVO_COMMAND = 0,
  ARM_STATE = 1,
  HEARTBEAT = 2,
  STATUS = 3
};

constexpr std::uint8_t SERVO_COMMAND_VERSION = 1;
constexpr std::uint8_t ARM_STATE_VERSION = 1;
constexpr std::uint8_t HEARTBEAT_VERSION = 1;
constexpr std::uint8_t STATUS_VERSION = 1;

constexpr std::uint8_t MESSAGE_VERSIONS[] = {SERVO_COMMAND_VERSION, ARM_STATE_VERSION,
                                             HEARTBEAT_VERSION, STATUS_VERSION};

enum class ArmState : std::uint8_t { DISARMED = 0, ARMED = 1 };

enum class WatchdogState : std::uint8_t { OK = 0, FAULT = 1 };

enum class ProtocolErrorCode : std::uint8_t {
  NONE = 0,
  UNKNOWN_TYPE = 1,
  UNKNOWN_VERSION = 2,
  INVALIDE_FRAME_LENGTH = 3};

struct ServoCommandV1 {
  std::uint8_t servo_id;
  std::uint8_t sens;
  std::int16_t angle;
};

struct ArmStateV1 {
  ArmState state;
};

struct StatusV1 {
  ArmState arm_state;
  WatchdogState watchdog_state;
  std::uint16_t crc_error_count;
  std::uint8_t protocol_error_count;
  ProtocolErrorCode protocol_error_code;
  std::uint8_t protocol_error_value;
};

}  // namespace foxibot::protocol
