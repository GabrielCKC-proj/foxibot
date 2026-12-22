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

TEST(Framing, EncodeArmStateV1) {
  fp::ArmStateV1 message{.state = fp::ArmState::ARMED};
  std::uint8_t frame[7];

  std::size_t size = fp::encoder(message, frame, 7);

  EXPECT_EQ(size, 7u);

  EXPECT_EQ(frame[0], 0xAA);  // START
  EXPECT_EQ(frame[1], 0x01);  // ARM_STATE
  EXPECT_EQ(frame[2], 0x01);  // VERSION
  EXPECT_EQ(frame[3], 0x01);  // LENGTH
  EXPECT_EQ(frame[4], 0x01);  // ARMED
  EXPECT_EQ(frame[5], 0x54);  // CRC LOW
  EXPECT_EQ(frame[6], 0xE6);  // CRC HIGH
}
TEST(Framing, EncodeHalfAngleServoCommand) {
  fp::ServoCommandV1 message{.servo_id = 3, .sens = 0, .angle = 9000};
  std::uint8_t frame[10];

  std::size_t size = fp::encoder(message, frame, 10);

  EXPECT_EQ(size, 10u);

  EXPECT_EQ(frame[0], 0xAA);  // START
  EXPECT_EQ(frame[1], 0x00);  // SERVO_COMMAND
  EXPECT_EQ(frame[2], 0x01);  // VERSION
  EXPECT_EQ(frame[3], 0x04);  // LENGTH
  EXPECT_EQ(frame[4], 0x03);  // SERVO ID
  EXPECT_EQ(frame[5], 0x00);  // SERVO SENS
  EXPECT_EQ(frame[6], 0x28);  // SERVO ANGLE LOW
  EXPECT_EQ(frame[7], 0x23);  // SERVO ANGLE HIGHs
  EXPECT_EQ(frame[8], 0xFA);  // CRC LOW
  EXPECT_EQ(frame[9], 0x3D);  // CRC HIGHs
}
TEST(Framing, EncodeStatusV1) {
  fp::StatusV1 message{.arm_state = fp::ArmState::ARMED,
                       .watchdog_state = fp::WatchdogState::OK,
                       .crc_error_count = 42,
                       .protocol_error_count = 3,
                       .protocol_error_code = fp::ProtocolErrorCode::UNKNOWN_TYPE,
                       .protocol_error_value = 0x42};

  std::uint8_t frame[13];

  std::size_t size = fp::encoder(message, frame, 13);

  EXPECT_EQ(size, 13u);

  EXPECT_EQ(frame[0], 0xAA);  // START
  EXPECT_EQ(frame[1], 0x03);  // STATUS
  EXPECT_EQ(frame[2], 0x01);  // VERSION
  EXPECT_EQ(frame[3], 0x07);  // LENGTH

  EXPECT_EQ(frame[4], 0x01);  // ARMED
  EXPECT_EQ(frame[5], 0x00);  // WATCHDOG OK

  EXPECT_EQ(frame[6], 0x2A);  // CRC_ERROR_COUNT LOW
  EXPECT_EQ(frame[7], 0x00);  // CRC_ERROR_COUNT HIGH

  EXPECT_EQ(frame[8], 0x03);   // PROTOCOL_ERROR_COUNT
  EXPECT_EQ(frame[9], 0x01);   // UNKNOWN_TYPE
  EXPECT_EQ(frame[10], 0x42);  // offending TYPE value

  EXPECT_EQ(frame[11], 0x51);  // CRC LOW
  EXPECT_EQ(frame[12], 0x88);  // CRC HIGH
}

TEST(Framing, EncodeHeartbeatV1) {
  std::uint8_t frame[6];

  std::size_t size =
      fp::encodeFrame(fp::MessageType::HEARTBEAT, fp::HEARTBEAT_VERSION, nullptr, 0, frame, 6);

  EXPECT_EQ(size, 6u);

  EXPECT_EQ(frame[0], 0xAA);  // START
  EXPECT_EQ(frame[1], 0x02);  // HEARTBEAT
  EXPECT_EQ(frame[2], 0x01);  // VERSION
  EXPECT_EQ(frame[3], 0x00);  // LENGTH

  EXPECT_EQ(frame[4], 0xCD);  // CRC LOW
  EXPECT_EQ(frame[5], 0x91);  // CRC HIGH
}

TEST(Framing, BufferSizeTest) {
  std::uint8_t frame[5] = {0xAA, 0xAA, 0xAA, 0xAA, 0xAA};
  std::uint8_t payload[1] = {1};
  std::size_t size =
      fp::encodeFrame(fp::MessageType::ARM_STATE, fp::ARM_STATE_VERSION, payload, 1, frame, 5);

  EXPECT_EQ(size, 0u);
  EXPECT_EQ(frame[0], 0xAA);
}

// Decoder tests: reference frames are independent of the encoder.
namespace {

using Result = fp::DecodeResult;

// Every byte except the last must leave the decoder in INCOMPLETE.
void expectDecodeResult(fp::DecoderFrame & decoder, const std::uint8_t * frame, std::size_t size,
                        Result expected) {
  ASSERT_GT(size, 0u);
  for (std::size_t i = 0; i < size - 1; i++) {
    EXPECT_EQ(decoder.decoder(frame[i]), Result::INCOMPLETE);
  }
  EXPECT_EQ(decoder.decoder(frame[size - 1]), expected);
}

void expectValidFrame(fp::DecoderFrame & decoder, const std::uint8_t * frame, std::size_t size) {
  expectDecodeResult(decoder, frame, size, Result::FRAME_READY);
  ASSERT_EQ(decoder.getFrameSize(), size);
  const std::uint8_t * decoded = decoder.getFrame();
  for (std::size_t i = 0; i < size; i++) {
    EXPECT_EQ(decoded[i], frame[i]);
  }
}

constexpr std::uint8_t HEARTBEAT_FRAME[] = {0xAA, 0x02, 0x01, 0x00, 0xCD, 0x91};

// An error must reset the decoder so the next valid frame can be received.
void expectRejectedFrame(const std::uint8_t * frame, std::size_t size, Result expected) {
  fp::DecoderFrame decoder;
  expectDecodeResult(decoder, frame, size, expected);
  EXPECT_EQ(decoder.getFrameSize(), 0u);
  expectValidFrame(decoder, HEARTBEAT_FRAME, sizeof(HEARTBEAT_FRAME));
}

}  // namespace

TEST(Framing, DecodeArmStateV1) {
  fp::DecoderFrame decoder;
  const std::uint8_t frame[] = {0xAA, 0x01, 0x01, 0x01, 0x01, 0x54, 0xE6};
  expectValidFrame(decoder, frame, sizeof(frame));
}

TEST(Framing, DecodeServoCommandV1) {
  fp::DecoderFrame decoder;
  const std::uint8_t frame[] = {0xAA, 0x00, 0x01, 0x04, 0x03, 0x00, 0x28, 0x23, 0xFA, 0x3D};
  expectValidFrame(decoder, frame, sizeof(frame));
}

TEST(Framing, DecodeStatusV1) {
  fp::DecoderFrame decoder;
  const std::uint8_t frame[] = {0xAA, 0x03, 0x01, 0x07, 0x01, 0x00, 0x2A,
                                0x00, 0x03, 0x01, 0x42, 0x51, 0x88};
  expectValidFrame(decoder, frame, sizeof(frame));
}

TEST(Framing, DecodeHeartbeatV1) {
  fp::DecoderFrame decoder;
  expectValidFrame(decoder, HEARTBEAT_FRAME, sizeof(HEARTBEAT_FRAME));
}

TEST(Framing, DecodeInvalidCrc) {
  const std::uint8_t frame[] = {0xAA, 0x01, 0x01, 0x01, 0x01, 0x55, 0xE6};
  expectRejectedFrame(frame, sizeof(frame), Result::CRC_ERROR);
}

TEST(Framing, DecodeLengthTooLarge) {
  // Rejected as soon as LEN is received, without waiting for payload or CRC.
  const std::uint8_t frame[] = {0xAA, 0x03, 0x01, 0x08};
  expectRejectedFrame(frame, sizeof(frame), Result::LENGTH_ERROR);
}

TEST(Framing, DecodeUnknownType) {
  // Valid CRC for an unknown message type.
  const std::uint8_t frame[] = {0xAA, 0x42, 0x01, 0x00, 0x60, 0x8C};
  expectRejectedFrame(frame, sizeof(frame), Result::UNKNOWN_TYPE);
}

TEST(Framing, DecodeUnknownVersion) {
  // Valid CRC for ARM_STATE with VERSION = 2.
  const std::uint8_t frame[] = {0xAA, 0x01, 0x02, 0x01, 0x01, 0x04, 0xBF};
  expectRejectedFrame(frame, sizeof(frame), Result::UNKNOWN_VERSION);
}

TEST(Framing, DecodeCrcBeforeVersion) {
  // Unknown version AND invalid CRC: CRC_ERROR must take priority.
  const std::uint8_t frame[] = {0xAA, 0x01, 0x02, 0x01, 0x01, 0x05, 0xBF};
  expectRejectedFrame(frame, sizeof(frame), Result::CRC_ERROR);
}

TEST(Framing, DecodeHeartbeatWithPayload) {
  const std::uint8_t frame[] = {0xAA, 0x02, 0x01, 0x01, 0x01, 0x88, 0x7D};
  expectRejectedFrame(frame, sizeof(frame), Result::LENGTH_ERROR);
}

TEST(Framing, DecodeArmStateWithoutPayload) {
  const std::uint8_t frame[] = {0xAA, 0x01, 0x01, 0x00, 0x9D, 0xC8};
  expectRejectedFrame(frame, sizeof(frame), Result::LENGTH_ERROR);
}

TEST(Framing, DecodeNoiseBeforeStart) {
  fp::DecoderFrame decoder;
  const std::uint8_t noise[] = {0x00, 0x42, 0xFF};
  for (std::uint8_t byte : noise) {
    EXPECT_EQ(decoder.decoder(byte), Result::INCOMPLETE);
    EXPECT_EQ(decoder.getFrameSize(), 0u);
  }
  expectValidFrame(decoder, HEARTBEAT_FRAME, sizeof(HEARTBEAT_FRAME));
}

TEST(Framing, DecodeStartByteInsidePayload) {
  // The payload contains 0xAA and the CRC low byte is zero.
  fp::DecoderFrame decoder;
  const std::uint8_t frame[] = {0xAA, 0x00, 0x01, 0x04, 0x03, 0x00, 0xAA, 0x23, 0x00, 0x40};
  expectValidFrame(decoder, frame, sizeof(frame));
}

TEST(Framing, DecodeTwoFramesWithReset) {
  fp::DecoderFrame decoder;
  const std::uint8_t frame[] = {0xAA, 0x01, 0x01, 0x01, 0x01, 0x54, 0xE6};
  expectValidFrame(decoder, frame, sizeof(frame));
  decoder.reset();
  EXPECT_EQ(decoder.getFrameSize(), 0u);
  expectValidFrame(decoder, HEARTBEAT_FRAME, sizeof(HEARTBEAT_FRAME));
}

TEST(Framing, DecodeResetDuringReception) {
  fp::DecoderFrame decoder;
  EXPECT_EQ(decoder.getFrameSize(), 0u);
  EXPECT_EQ(decoder.decoder(0xAA), Result::INCOMPLETE);
  EXPECT_EQ(decoder.decoder(0x01), Result::INCOMPLETE);
  EXPECT_EQ(decoder.getFrameSize(), 2u);
  decoder.reset();
  EXPECT_EQ(decoder.getFrameSize(), 0u);
  expectValidFrame(decoder, HEARTBEAT_FRAME, sizeof(HEARTBEAT_FRAME));
}

// STATUS deserialization tests (Raspberry Pi reception).
// Reference CRC bytes were calculated independently of the encoder.
namespace {

constexpr std::uint8_t STATUS_REFERENCE[] = {0xAA, 0x03, 0x01, 0x07, 0x00, 0x01, 0x34,
                                             0x12, 0xA5, 0x02, 0x42, 0xC2, 0x12};

void expectStatusReference(const fp::StatusV1 & message) {
  EXPECT_EQ(message.arm_state, fp::ArmState::DISARMED);
  EXPECT_EQ(message.watchdog_state, fp::WatchdogState::FAULT);
  EXPECT_EQ(message.crc_error_count, 0x1234u);
  EXPECT_EQ(message.protocol_error_count, 0xA5u);
  EXPECT_EQ(message.protocol_error_code, fp::ProtocolErrorCode::UNKNOWN_VERSION);
  EXPECT_EQ(message.protocol_error_value, 0x42u);
}

}  // namespace

TEST(Framing, DeserializeStatusV1) {
  fp::StatusV1 message{};
  ASSERT_TRUE(fp::deserialize(STATUS_REFERENCE, sizeof(STATUS_REFERENCE), message));
  expectStatusReference(message);
}

TEST(Framing, DeserializeStatusZeroValues) {
  const std::uint8_t frame[] = {0xAA, 0x03, 0x01, 0x07, 0x00, 0x00, 0x00,
                                0x00, 0x00, 0x00, 0x00, 0xCD, 0x7C};

  // Start with nonzero values to check that every field is overwritten.
  fp::StatusV1 message{fp::ArmState::ARMED,
                       fp::WatchdogState::FAULT,
                       0xFFFF,
                       0xFF,
                       fp::ProtocolErrorCode::UNKNOWN_TYPE,
                       0xFF};

  ASSERT_TRUE(fp::deserialize(frame, sizeof(frame), message));

  EXPECT_EQ(message.arm_state, fp::ArmState::DISARMED);
  EXPECT_EQ(message.watchdog_state, fp::WatchdogState::OK);
  EXPECT_EQ(message.crc_error_count, 0u);
  EXPECT_EQ(message.protocol_error_count, 0u);
  EXPECT_EQ(message.protocol_error_code, fp::ProtocolErrorCode::NONE);
  EXPECT_EQ(message.protocol_error_value, 0u);
}

TEST(Framing, DeserializeStatusMaxCounters) {
  const std::uint8_t frame[] = {0xAA, 0x03, 0x01, 0x07, 0x01, 0x01, 0xFF,
                                0xFF, 0xFF, 0x01, 0xFF, 0xA2, 0x72};

  fp::StatusV1 message{};

  ASSERT_TRUE(fp::deserialize(frame, sizeof(frame), message));

  EXPECT_EQ(message.arm_state, fp::ArmState::ARMED);
  EXPECT_EQ(message.watchdog_state, fp::WatchdogState::FAULT);
  EXPECT_EQ(message.crc_error_count, 65535u);
  EXPECT_EQ(message.protocol_error_count, 255u);
  EXPECT_EQ(message.protocol_error_code, fp::ProtocolErrorCode::UNKNOWN_TYPE);
  EXPECT_EQ(message.protocol_error_value, 255u);
}

TEST(Framing, DeserializeStatusInvalidFrameSize) {
  fp::StatusV1 message{};
  const std::uint8_t oversized[14] = {};

  for (std::size_t size = 0; size < sizeof(STATUS_REFERENCE); ++size) {
    EXPECT_FALSE(fp::deserialize(STATUS_REFERENCE, size, message));
  }

  EXPECT_FALSE(fp::deserialize(oversized, sizeof(oversized), message));
}

TEST(Framing, DeserializeStatusWrongType) {
  // Correct physical size and CRC, but TYPE is SERVO_COMMAND.
  const std::uint8_t frame[] = {0xAA, 0x00, 0x01, 0x07, 0x00, 0x00, 0x00,
                                0x00, 0x00, 0x00, 0x00, 0x02, 0xCD};

  fp::StatusV1 message{};

  EXPECT_FALSE(fp::deserialize(frame, sizeof(frame), message));
}

TEST(Framing, DeserializeStatusWrongPayloadLength) {
  // Deliberately inconsistent header: buffer has 13 bytes but LEN is 6.
  const std::uint8_t frame[13] = {0xAA, 0x03, 0x01, 0x06};

  fp::StatusV1 message{};

  EXPECT_FALSE(fp::deserialize(frame, sizeof(frame), message));
}

TEST(Framing, DeserializeStatusInvalidArmState) {
  const std::uint8_t frame[] = {0xAA, 0x03, 0x01, 0x07, 0x02, 0x00, 0x00,
                                0x00, 0x00, 0x00, 0x00, 0x2E, 0x1C};

  fp::StatusV1 message{};

  EXPECT_FALSE(fp::deserialize(frame, sizeof(frame), message));
}

TEST(Framing, DeserializeStatusInvalidWatchdogState) {
  const std::uint8_t frame[] = {0xAA, 0x03, 0x01, 0x07, 0x00, 0x02, 0x00,
                                0x00, 0x00, 0x00, 0x00, 0x8D, 0xF7};

  fp::StatusV1 message{};

  EXPECT_FALSE(fp::deserialize(frame, sizeof(frame), message));
}

TEST(Framing, DeserializeStatusInvalidProtocolErrorCode) {
  const std::uint8_t frame[] = {0xAA, 0x03, 0x01, 0x07, 0x00, 0x00, 0x00,
                                0x00, 0x00, 0x03, 0x00, 0x9E, 0x29};

  fp::StatusV1 message{};

  EXPECT_FALSE(fp::deserialize(frame, sizeof(frame), message));
}

TEST(Framing, DecodeAndDeserializeStatusV1) {
  fp::DecoderFrame decoder;

  for (std::size_t i = 0; i < sizeof(STATUS_REFERENCE) - 1; ++i) {
    ASSERT_EQ(decoder.decoder(STATUS_REFERENCE[i]), Result::INCOMPLETE);
  }

  ASSERT_EQ(decoder.decoder(STATUS_REFERENCE[sizeof(STATUS_REFERENCE) - 1]), Result::FRAME_READY);

  ASSERT_EQ(decoder.getFrameSize(), sizeof(STATUS_REFERENCE));

  fp::StatusV1 message{};

  ASSERT_TRUE(fp::deserialize(decoder.getFrame(), decoder.getFrameSize(), message));

  decoder.reset();

  expectStatusReference(message);

  EXPECT_EQ(decoder.getFrameSize(), 0u);
}
// ARM_STATE deserialization tests.

TEST(Framing, DeserializeArmStateInvalidFrameSize) {
  const std::uint8_t frame[] = {0xAA, 0x01, 0x01, 0x01, 0x00, 0x75, 0xF6, 0x00};

  fp::ArmStateV1 message{};

  EXPECT_FALSE(fp::deserialize(frame, sizeof(frame), message));
}

TEST(Framing, DeserializeArmStateInvalidFrameType) {
  const std::uint8_t frame[] = {0xAA, 0x03, 0x01, 0x01, 0x00, 0x1D, 0x1B};

  fp::ArmStateV1 message{};

  EXPECT_FALSE(fp::deserialize(frame, sizeof(frame), message));
}

TEST(Framing, DeserializeArmStateInvalidFrameVersion) {
  const std::uint8_t frame[] = {0xAA, 0x01, 0x02, 0x01, 0x00, 0x25, 0xAF};

  fp::ArmStateV1 message{};

  EXPECT_FALSE(fp::deserialize(frame, sizeof(frame), message));
}

TEST(Framing, DeserializeArmStateInvalidPayloadLength) {
  const std::uint8_t frame[] = {0xAA, 0x01, 0x01, 0x02, 0x00, 0x26, 0xA3};

  fp::ArmStateV1 message{};

  EXPECT_FALSE(fp::deserialize(frame, sizeof(frame), message));
}

TEST(Framing, DeserializeArmStateInvalidPayloadValue) {
  const std::uint8_t frame[] = {0xAA, 0x01, 0x01, 0x01, 0x03, 0x16, 0xC6};

  fp::ArmStateV1 message{};

  EXPECT_FALSE(fp::deserialize(frame, sizeof(frame), message));
}

TEST(Framing, DeserializeArmStateDisabled) {
  const std::uint8_t frame[] = {0xAA, 0x01, 0x01, 0x01, 0x00, 0x75, 0xF6};

  fp::ArmStateV1 message{fp::ArmState::ARMED};

  ASSERT_TRUE(fp::deserialize(frame, sizeof(frame), message));
  EXPECT_EQ(message.state, fp::ArmState::DISARMED);
}

TEST(Framing, DeserializeArmStateEnabled) {
  const std::uint8_t frame[] = {0xAA, 0x01, 0x01, 0x01, 0x01, 0x54, 0xE6};

  fp::ArmStateV1 message{fp::ArmState::DISARMED};

  ASSERT_TRUE(fp::deserialize(frame, sizeof(frame), message));
  EXPECT_EQ(message.state, fp::ArmState::ARMED);
}

TEST(Framing, DeserializeServoCommandeInvalidSize) {
  const std::uint8_t frame[] = {0xAA, 0x01, 0x04, 0x05, 0x00, 0x28, 0x23, 0x63, 0x1A};

  fp::ServoCommandV1 message{};

  EXPECT_FALSE(fp::deserialize(frame, sizeof(frame), message));
}
TEST(Framing, DeserializeServoCommandeInvalidType) {
  const std::uint8_t frame[] = {0xAA, 0x01, 0x01, 0x04, 0x05, 0x00, 0x28, 0x23, 0x63, 0x1A};

  fp::ServoCommandV1 message{};

  EXPECT_FALSE(fp::deserialize(frame, sizeof(frame), message));
}
TEST(Framing, DeserializeServoCommandeInvalidVersion) {
  const std::uint8_t frame[] = {0xAA, 0x00, 0x02, 0x04, 0x05, 0x00, 0x28, 0x23, 0x63, 0x1A};

  fp::ServoCommandV1 message{};

  EXPECT_FALSE(fp::deserialize(frame, sizeof(frame), message));
}
TEST(Framing, DeserializeServoCommandeInvalidPayloadLength) {
  const std::uint8_t frame[] = {0xAA, 0x00, 0x01, 0x05, 0x05, 0x00, 0x28, 0x23, 0x63, 0x1A};

  fp::ServoCommandV1 message{};

  EXPECT_FALSE(fp::deserialize(frame, sizeof(frame), message));
}
TEST(Framing, DeserializeServoCommandeInvalidServoId) {
  const std::uint8_t frame[] = {0xAA, 0x00, 0x01, 0x04, 0x15, 0x00, 0x28, 0x23, 0x63, 0x1A};

  fp::ServoCommandV1 message{};

  EXPECT_FALSE(fp::deserialize(frame, sizeof(frame), message));
}
TEST(Framing, DeserializeServoCommandeInvalidSens) {
  const std::uint8_t frame[] = {0xAA, 0x00, 0x01, 0x04, 0x05, 0x02, 0x28, 0x23, 0x63, 0x1A};

  fp::ServoCommandV1 message{};

  EXPECT_FALSE(fp::deserialize(frame, sizeof(frame), message));
}

TEST(Framing, DeserializeServoCommandValidIdModified) {
  const std::uint8_t frame[] = {0xAA, 0x00, 0x01, 0x04, 0x01, 0x00, 0x28, 0x23, 0x63, 0x1A};
  fp::ServoCommandV1 message{5, 0, 9000};

  ASSERT_TRUE(fp::deserialize(frame, sizeof(frame), message));
  EXPECT_EQ(message.servo_id, 1);
}
TEST(Framing, DeserializeServoCommandeZeroAngle) {
  const std::uint8_t frame[] = {0xAA, 0x00, 0x01, 0x04, 0x05, 0x00, 0x00, 0x00, 0x63, 0x1A};
  fp::ServoCommandV1 message{5, 0, 9000};

  ASSERT_TRUE(fp::deserialize(frame, sizeof(frame), message));
  EXPECT_EQ(message.angle, 0);
}
TEST(Framing, DeserializeServoCommandPositiveAngle) {
  const std::uint8_t frame[] = {0xAA, 0x00, 0x01, 0x04, 0x05, 0x00, 0x28, 0x23, 0x63, 0x1A};
  fp::ServoCommandV1 message{5, 1, 9000};

  ASSERT_TRUE(fp::deserialize(frame, sizeof(frame), message));
  EXPECT_EQ(message.sens, 0);
}
TEST(Framing, DeserializeServoCommandNegativeAngle) {
  const std::uint8_t frame[] = {0xAA, 0x00, 0x01, 0x04, 0x05, 0x01, 0x28, 0x23, 0x63, 0x1A};
  fp::ServoCommandV1 message{5, 0, 9000};

  ASSERT_TRUE(fp::deserialize(frame, sizeof(frame), message));
  EXPECT_EQ(message.sens, 1);
}
