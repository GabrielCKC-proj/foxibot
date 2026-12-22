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
