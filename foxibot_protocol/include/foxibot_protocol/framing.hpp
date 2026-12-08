#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>

#include "foxibot_protocol/messages.hpp"

namespace foxibot::protocol {
constexpr std::uint8_t START_BYTE = 0xAA;

std::size_t encodeFrame(MessageType type, std::uint8_t version, const std::uint8_t * payload,
                        std::uint8_t payload_len, std::uint8_t * frame, std::size_t capacity);

std::size_t encoder(const ArmStateV1 & message, std::uint8_t * frame, std::size_t capacity);
std::size_t encoder(const ServoCommandV1 & message, std::uint8_t * frame, std::size_t capacity);
std::size_t encoder(const StatusV1 & message, std::uint8_t * frame, std::size_t capacity);

enum class DecodeResult : std::uint8_t {
  INCOMPLETE,
  FRAME_READY,
  CRC_ERROR,
  LENGTH_ERROR,
  UNKNOWN_TYPE,
  UNKNOWN_VERSION
};

class DecoderFrame {
public:
  // Constructor
  DecoderFrame();

  // Publics methodes
  DecodeResult decoder(std::uint8_t byte);
  void reset();
  const std::uint8_t * getFrame() const;
  std::size_t getFrameSize() const;

private:
  // Private attributes
  std::uint8_t state;
  std::uint8_t buffer[13];  // 13 = max size, the buffer size is influenced by the payload length
  std::uint8_t payload_length;  // length between 0 and 7
  std::uint8_t index;
};

bool deserialize(const std::uint8_t * frame, std::size_t size, ArmStateV1 & message);

bool deserialize(const std::uint8_t * frame, std::size_t size, ServoCommandV1 & message);

bool deserialize(const std::uint8_t * frame, std::size_t size, StatusV1 & message);
}  // namespace foxibot::protocol