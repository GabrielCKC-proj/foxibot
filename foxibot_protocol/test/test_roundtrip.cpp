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


#include <gtest/gtest.h>

#include "foxibot_protocol/crc.hpp"
#include "foxibot_protocol/framing.hpp"
#include "foxibot_protocol/messages.hpp"

namespace fp = foxibot::protocol;

TEST(Roundtrip, RoundTripServoCommand) {
  // Initialisation
  fp::ServoCommandV1 source{8, 1, 15000};
  fp::ServoCommandV1 received{};
  std::uint8_t frame[10]{};

  // Encoding
  // Payload size verification
  std::size_t size = fp::encoder(source, frame, sizeof(frame));
  ASSERT_EQ(size, 10U);

  // Decoding verifying the result
  fp::DecoderFrame decoder;
  for (std::size_t i = 0; i < size - 1; i++) {
    ASSERT_EQ(decoder.decoder(frame[i]), fp::DecodeResult::INCOMPLETE);
  }
  ASSERT_EQ(decoder.decoder(frame[size - 1]), fp::DecodeResult::FRAME_READY);

  // Exporting decode results
  const std::uint8_t * frameResult = decoder.getFrame();
  std::size_t sizeResult = decoder.getFrameSize();

  // Verifying the deserialization of decode results and reseting the decoder's buffers
  ASSERT_TRUE(fp::deserialize(frameResult, sizeResult, received));
  decoder.reset();

  // Verifying the messsage
  EXPECT_EQ(source.servo_id, received.servo_id);
  EXPECT_EQ(source.sens, received.sens);
  EXPECT_EQ(source.angle, received.angle);
}

TEST(Roundtrip, RoundTripArmState) {
  // Initialisation
  fp::ArmStateV1 source{fp::ArmState::ARMED};
  fp::ArmStateV1 received{};
  std::uint8_t frame[7]{};

  // Encoding
  // Payload size verification
  std::size_t size = fp::encoder(source, frame, sizeof(frame));
  ASSERT_EQ(size, 7U);

  // Decoding verifying the result
  fp::DecoderFrame decoder;
  for (std::size_t i = 0; i < size - 1; i++) {
    ASSERT_EQ(decoder.decoder(frame[i]), fp::DecodeResult::INCOMPLETE);
  }
  ASSERT_EQ(decoder.decoder(frame[size - 1]), fp::DecodeResult::FRAME_READY);

  // Exporting decode results
  const std::uint8_t * frameResult = decoder.getFrame();
  std::size_t sizeResult = decoder.getFrameSize();

  // Verifying the deserialization of decode results and reseting the decoder's buffers
  ASSERT_TRUE(fp::deserialize(frameResult, sizeResult, received));
  decoder.reset();

  // Verifying the messsage
  EXPECT_EQ(source.state, received.state);
}
TEST(Roundtrip, RoundTripStatus) {
  // Initialisation
  fp::StatusV1 source{fp::ArmState::ARMED,
                      fp::WatchdogState::FAULT,
                      0x1234,
                      3,
                      fp::ProtocolErrorCode::UNKNOWN_VERSION,
                      9};
  fp::StatusV1 received{};
  std::uint8_t frame[13]{};

  // Encoding
  // Payload size verification
  std::size_t size = fp::encoder(source, frame, sizeof(frame));
  ASSERT_EQ(size, 13U);

  // Decoding verifying the result
  fp::DecoderFrame decoder;
  for (std::size_t i = 0; i < size - 1; i++) {
    ASSERT_EQ(decoder.decoder(frame[i]), fp::DecodeResult::INCOMPLETE);
  }
  ASSERT_EQ(decoder.decoder(frame[size - 1]), fp::DecodeResult::FRAME_READY);

  // Exporting decode results
  const std::uint8_t * frameResult = decoder.getFrame();
  std::size_t sizeResult = decoder.getFrameSize();

  // Verifying the deserialization of decode results and reseting the decoder's buffers
  ASSERT_TRUE(fp::deserialize(frameResult, sizeResult, received));
  decoder.reset();

  // Verifying the messsage
  EXPECT_EQ(source.arm_state, received.arm_state);
  EXPECT_EQ(source.watchdog_state, received.watchdog_state);
  EXPECT_EQ(source.crc_error_count, received.crc_error_count);
  EXPECT_EQ(source.protocol_error_count, received.protocol_error_count);
  EXPECT_EQ(source.protocol_error_code, received.protocol_error_code);
  EXPECT_EQ(source.protocol_error_value, received.protocol_error_value);
}
TEST(Roundtrip, RoundTripHeatbeat) {
  std::uint8_t frame[6]{};

  // Encoding
  // Payload size verification
  std::size_t size = fp::encodeFrame(fp::MessageType::HEARTBEAT, fp::HEARTBEAT_VERSION, nullptr, 0,
                                     frame, sizeof(frame));
  ASSERT_EQ(size, 6U);

  // Decoding verifying the result
  fp::DecoderFrame decoder;
  for (std::size_t i = 0; i < size - 1; i++) {
    ASSERT_EQ(decoder.decoder(frame[i]), fp::DecodeResult::INCOMPLETE);
  }
  ASSERT_EQ(decoder.decoder(frame[size - 1]), fp::DecodeResult::FRAME_READY);

  // Exporting decode results
  const std::uint8_t * frameResult = decoder.getFrame();
  std::size_t sizeResult = decoder.getFrameSize();
  for (std::size_t i = 0; i < size; i++) {
    EXPECT_EQ(frameResult[i], frame[i]);
  }
  EXPECT_EQ(sizeResult, size);
}

TEST(Roundtrip, RoundTripTwoServoCommand) {
  // Initialisation first message
  fp::ServoCommandV1 source{8, 1, 15000};
  fp::ServoCommandV1 received{};
  std::uint8_t frame[10]{};

  // Encoding first message
  // Payload size verification
  std::size_t size = fp::encoder(source, frame, sizeof(frame));
  ASSERT_EQ(size, 10U);

  // Decoding verifying the result
  fp::DecoderFrame decoder;
  for (std::size_t i = 0; i < size - 1; i++) {
    ASSERT_EQ(decoder.decoder(frame[i]), fp::DecodeResult::INCOMPLETE);
  }
  ASSERT_EQ(decoder.decoder(frame[size - 1]), fp::DecodeResult::FRAME_READY);

  // Exporting decode results
  const std::uint8_t * frameResult = decoder.getFrame();
  std::size_t sizeResult = decoder.getFrameSize();

  // Verifying the deserialization of decode results and reseting the decoder's buffers
  ASSERT_TRUE(fp::deserialize(frameResult, sizeResult, received));
  decoder.reset();

  // Verifying the messsage
  EXPECT_EQ(source.servo_id, received.servo_id);
  EXPECT_EQ(source.sens, received.sens);
  EXPECT_EQ(source.angle, received.angle);

  // Initialisation second message
  fp::ServoCommandV1 source1{7, 1, 9000};
  fp::ServoCommandV1 received1{};
  std::uint8_t frame1[10]{};

  // Encoding second message
  // Payload size verification
  std::size_t size1 = fp::encoder(source1, frame1, sizeof(frame1));
  ASSERT_EQ(size1, 10U);

  // Decoding verifying the result
  fp::DecoderFrame decoder1;
  for (std::size_t i = 0; i < size1 - 1; i++) {
    ASSERT_EQ(decoder1.decoder(frame1[i]), fp::DecodeResult::INCOMPLETE);
  }
  ASSERT_EQ(decoder1.decoder(frame1[size1 - 1]), fp::DecodeResult::FRAME_READY);

  // Exporting decode results
  const std::uint8_t * frameResult1 = decoder1.getFrame();
  std::size_t sizeResult1 = decoder1.getFrameSize();

  // Verifying the deserialization of decode results and reseting the decoder's buffers
  ASSERT_TRUE(fp::deserialize(frameResult1, sizeResult1, received1));
  decoder1.reset();

  // Verifying the messsage
  EXPECT_EQ(source1.servo_id, received1.servo_id);
  EXPECT_EQ(source1.sens, received1.sens);
  EXPECT_EQ(source1.angle, received1.angle);
}
