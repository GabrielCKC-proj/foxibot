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


#include "foxibot_protocol/framing.hpp"

#include <cstddef>
#include <cstdint>

#include "foxibot_protocol/crc.hpp"
#include "foxibot_protocol/messages.hpp"

namespace foxibot::protocol {
std::size_t encodeFrame(MessageType type, std::uint8_t version, const std::uint8_t * payload,
                        std::uint8_t payload_len, std::uint8_t * frame, std::size_t capacity) {
  const std::size_t frame_size = 6 + static_cast<size_t>(payload_len);
  if (capacity < frame_size) {
    return 0;
  }

  frame[0] = START_BYTE;
  frame[1] = static_cast<std::uint8_t>(type);
  frame[2] = version;
  frame[3] = payload_len;
  for (int i = 0; i < payload_len; i++) {
    frame[4 + i] = payload[i];
  }
  std::uint16_t crc = crc_16(frame + 1, 3 + payload_len);
  frame[4 + payload_len] = static_cast<uint8_t>(crc & 0xFF);
  frame[5 + payload_len] = static_cast<uint8_t>(crc >> 8 & 0xFF);
  return 6 + payload_len;
}

std::size_t encoder(const ArmStateV1 & message, std::uint8_t * frame, std::size_t capacity) {
  std::uint8_t payload[1] = {static_cast<std::uint8_t>(message.state)};
  return encodeFrame(MessageType::ARM_STATE, ARM_STATE_VERSION, payload, 1, frame, capacity);
}
std::size_t encoder(const ServoCommandV1 & message, std::uint8_t * frame, std::size_t capacity) {
  std::uint8_t payload[4] = {static_cast<std::uint8_t>(message.servo_id),
                             static_cast<std::uint8_t>(message.sens),
                             static_cast<std::uint8_t>(message.angle & 0xFF),
                             static_cast<std::uint8_t>(message.angle >> 8 & 0xFF)};
  return encodeFrame(MessageType::SERVO_COMMAND, SERVO_COMMAND_VERSION, payload, 4, frame,
                     capacity);
}
std::size_t encoder(const StatusV1 & message, std::uint8_t * frame, std::size_t capacity) {
  std::uint8_t payload[7] = {static_cast<std::uint8_t>(message.arm_state),
                             static_cast<std::uint8_t>(message.watchdog_state),
                             static_cast<std::uint8_t>(message.crc_error_count & 0xFF),
                             static_cast<std::uint8_t>(message.crc_error_count >> 8 & 0xFF),
                             static_cast<std::uint8_t>(message.protocol_error_count),
                             static_cast<std::uint8_t>(message.protocol_error_code),
                             static_cast<std::uint8_t>(message.protocol_error_value)};
  return encodeFrame(MessageType::STATUS, STATUS_VERSION, payload, 7, frame, capacity);
}

DecoderFrame::DecoderFrame() { reset(); }

DecodeResult DecoderFrame::decoder(std::uint8_t byte) {
  if (state == 6) {
    reset();
  }
  switch (state) {
    case 0:  // Start_byte verification
      if (byte == START_BYTE) {
        state++;
      } else {
        reset();
        return DecodeResult::INCOMPLETE;
      }
      buffer[index] = byte;
      index++;
      break;
    case 1:
      buffer[index] = byte;
      index++;
      state++;
      break;
    case 2:
      buffer[index] = byte;
      index++;
      state++;
      break;
    case 3:
      buffer[index] = byte;
      if (byte > 7) {
        reset();
        return DecodeResult::LENGTH_ERROR;
      }
      payload_length = byte;
      index++;
      if (payload_length == 0) {
        state += 2;  // Sauter le PAYLOAD
      } else {
        state++;  // Réception du PAYLOAD
      }
      break;
    case 4:
      buffer[index] = byte;
      index++;
      if (index == 4 + payload_length) {
        state++;
      }
      break;
    case 5:
      buffer[index] = byte;
      index++;

      if (index == 6 + payload_length) {
        std::uint16_t crc_calculated = crc_16(buffer + 1, 3 + payload_length);
        std::uint16_t crc_received =
            buffer[index - 2] | (static_cast<std::uint16_t>(buffer[index - 1]) << 8);
        if (crc_calculated != crc_received) {
          reset();
          return DecodeResult::CRC_ERROR;
        }
        if (buffer[1] >= sizeof(MESSAGE_VERSIONS)) {
          reset();
          return DecodeResult::UNKNOWN_TYPE;
        }

        if (buffer[2] != MESSAGE_VERSIONS[buffer[1]]) {
          reset();
          return DecodeResult::UNKNOWN_VERSION;
        }
        if (payload_length != 0 && buffer[1] == static_cast<std::uint8_t>(MessageType::HEARTBEAT)) {
          reset();
          return DecodeResult::LENGTH_ERROR;
        } else if (payload_length == 0 &&
                   buffer[1] != static_cast<std::uint8_t>(MessageType::HEARTBEAT)) {
          reset();
          return DecodeResult::LENGTH_ERROR;
        }
        state++;
        return DecodeResult::FRAME_READY;
      }
      break;
  }
  return DecodeResult::INCOMPLETE;
}
void DecoderFrame::reset() {
  state = 0;
  payload_length = 0;
  index = 0;
  for (int i = 0; i < 13; i++) {
    buffer[i] = 0;
  }
}
const std::uint8_t * DecoderFrame::getFrame() const { return buffer; }
std::size_t DecoderFrame::getFrameSize() const { return index; }

bool deserialize(const std::uint8_t * frame, std::size_t size, ArmStateV1 & message) {
  // Frame size verification
  if (size != 7) {
    return false;
  }

  // Message type verification
  if (frame[1] != static_cast<std::uint8_t>(MessageType::ARM_STATE)) {
    return false;
  }

  // Version verification
  if (frame[2] != ARM_STATE_VERSION) {
    return false;
  }

  // Payload length verification
  const std::uint8_t payload_length = frame[3];
  if (payload_length != 1) {
    return false;
  }

  // Payload value verification
  const std::uint8_t * payload = &frame[4];

  if (payload[0] > 1) {
    return false;
  }

  // Message rebuild
  message.state = static_cast<ArmState>(payload[0]);

  return true;
}

bool deserialize(const std::uint8_t * frame, std::size_t size,
                 ServoCommandV1 & message) {  // Frame size verification
  if (size != 10) {
    return false;
  }

  // Message type verification
  if (frame[1] != static_cast<std::uint8_t>(MessageType::SERVO_COMMAND)) {
    return false;
  }

  // Version verification
  if (frame[2] != SERVO_COMMAND_VERSION) {
    return false;
  }

  // Payload length verification
  const std::uint8_t payload_length = frame[3];
  if (payload_length != 4) {
    return false;
  }

  // Payload value verification
  const std::uint8_t * payload = &frame[4];

  if (payload[0] > 11 || payload[1] > 1) {
    return false;
  }

  // Message rebuild
  message.servo_id = static_cast<std::uint8_t>(payload[0]);
  message.sens = static_cast<std::uint8_t>(payload[1]);
  message.angle = static_cast<std::int16_t>(payload[2] | static_cast<uint16_t>(payload[3] << 8));

  return true;
}

bool deserialize(const std::uint8_t * frame, std::size_t size, StatusV1 & message) {
  // Frame size verification
  if (size != 13) {
    return false;
  }

  // Message type verification
  if (frame[1] != static_cast<std::uint8_t>(MessageType::STATUS)) {
    return false;
  }

  // Version verification
  if (frame[2] != STATUS_VERSION) {
    return false;
  }

  // Payload length verification
  const std::uint8_t payload_length = frame[3];
  if (payload_length != 7) {
    return false;
  }

  // Payload value verification
  const std::uint8_t * payload = &frame[4];

  if (payload[0] > 1 || payload[1] > 1 || payload[5] > 2) {
    return false;
  }

  // Message rebuild
  message.arm_state = static_cast<ArmState>(payload[0]);
  message.watchdog_state = static_cast<WatchdogState>(payload[1]);
  message.crc_error_count = payload[2] | (static_cast<std::uint16_t>(payload[3]) << 8);
  message.protocol_error_count = payload[4];
  message.protocol_error_code = static_cast<ProtocolErrorCode>(payload[5]);
  message.protocol_error_value = payload[6];

  return true;
}
}  // namespace foxibot::protocol
