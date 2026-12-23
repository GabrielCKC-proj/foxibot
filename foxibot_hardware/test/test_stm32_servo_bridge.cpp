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


#include <chrono>
#include <cstddef>
#include <cstdint>
#include <thread>
#include <vector>

#include "fake_serial_port.hpp"
#include "foxibot_hardware/hardware_manager.hpp"
#include "foxibot_hardware/mock_servo_driver.hpp"
#include "foxibot_hardware/servo_config.hpp"
#include "foxibot_hardware/stm32_servo_bridge.hpp"
#include "gtest/gtest.h"

namespace fh = foxibot::hardware;

const std::vector<std::uint8_t> HEARTBEAT_FRAME{0xAA, 0x02, 0x01, 0x00, 0xCD, 0x91};
const std::vector<std::uint8_t> ARMED_FRAME{0xAA, 0x01, 0x01, 0x01, 0x01, 0x54, 0xE6};
const std::vector<std::uint8_t> DISARMED_FRAME{0xAA, 0x01, 0x01, 0x01, 0x00, 0x75, 0xF6};
const std::vector<std::uint8_t> COMMAND_HALF_FRAME{0xAA, 0x00, 0x01, 0x04, 0x02,
                                                   0x00, 0x28, 0x23, 0x4E, 0x4B};
const std::vector<std::uint8_t> DISARMED_STATUS_OK_FRAME{0xAA, 0x03, 0x01, 0x07, 0x00, 0x00, 0x00,
                                                         0x00, 0x00, 0x00, 0x00, 0xCD, 0x7C};
const std::vector<std::uint8_t> ARMED_STATUS_OK_FRAME{0xAA, 0x03, 0x01, 0x07, 0x01, 0x00, 0x00,
                                                      0x00, 0x00, 0x00, 0x00, 0xAC, 0xC4};
const std::vector<std::uint8_t> DISARMED_STATUS_NOK_FRAME{0xAA, 0x03, 0x01, 0x07, 0x00, 0x01, 0x00,
                                                          0x00, 0x00, 0x00, 0x00, 0x6D, 0x39};

void sendStatusV1(fh::FakeSerialPort & port, const foxibot::protocol::StatusV1 & status) {
  std::uint8_t frame[13]{};
  const std::size_t size = foxibot::protocol::encoder(status, frame, sizeof(frame));
  ASSERT_GT(size, 0u);  // 0 = échec de l'encodage
  for (std::size_t i = 0; i < size; i++) {
    port.to_read.push_back(frame[i]);
  }
}

void arm(fh::Stm32ServoBridge & bridge, fh::FakeSerialPort & port, fh::TimePoint & t) {
  foxibot::protocol::StatusV1 status{};

  bridge.write(t);
  sendStatusV1(port, status);
  bridge.read(t);
  ASSERT_TRUE(bridge.setEnabled(true));
  t += std::chrono::milliseconds(200);
  bridge.write(t);
  status.arm_state = foxibot::protocol::ArmState::ARMED;
  sendStatusV1(port, status);
  bridge.read(t);
  ASSERT_TRUE(bridge.state().armed);
  port.written.clear();
}

TEST(Stm32ServoBridge, FirstWriteTest) {
  fh::ServoConfigs configs;
  configs.fill(fh::ServoConfig{0.5, 0.5, 90.0, 1.0});
  fh::FakeSerialPort port;
  fh::Stm32ServoBridge bridge(port, configs);
  fh::TimePoint t{};

  EXPECT_TRUE(bridge.write(t));
  EXPECT_EQ(port.written, HEARTBEAT_FRAME);
}

TEST(Stm32ServoBridge, HeartbeatPeriod) {
  fh::ServoConfigs configs;
  configs.fill(fh::ServoConfig{0.5, 0.5, 90.0, 1.0});
  fh::FakeSerialPort port;
  fh::Stm32ServoBridge bridge(port, configs);
  fh::TimePoint t{};

  for (int i = 0; i < 51; i++) {
    EXPECT_TRUE(bridge.write(t));
    t += std::chrono::milliseconds(20);
  }

  EXPECT_EQ(port.written.size(), 36u);
}

TEST(Stm32ServoBridge, EnableRefusedBeforeStatus) {
  fh::ServoConfigs configs;
  configs.fill(fh::ServoConfig{0.5, 0.5, 90.0, 1.0});
  fh::FakeSerialPort port;
  fh::Stm32ServoBridge bridge(port, configs);
  fh::TimePoint t{};

  EXPECT_FALSE(bridge.setEnabled(true));
}

TEST(Stm32ServoBridge, ArmSequence) {
  fh::ServoConfigs configs;
  configs.fill(fh::ServoConfig{-0.5, 0.5, 90.0, 1.0});
  fh::FakeSerialPort port;
  fh::Stm32ServoBridge bridge(port, configs);
  fh::TimePoint t{};

  foxibot::protocol::StatusV1 status{};
  sendStatusV1(port, status);
  bridge.read(t);

  EXPECT_TRUE(bridge.setEnabled(true));

  t += std::chrono::milliseconds(200);
  EXPECT_TRUE(bridge.write(t));

  std::vector<std::uint8_t> expected = HEARTBEAT_FRAME;
  expected.insert(expected.end(), ARMED_FRAME.begin(), ARMED_FRAME.end());
  EXPECT_EQ(port.written, expected);
}

TEST(Stm32ServoBridge, EnableAcceptedAfterStatus) {
  fh::ServoConfigs configs;
  configs.fill(fh::ServoConfig{0.5, 0.5, 90.0, 1.0});
  fh::FakeSerialPort port;
  fh::Stm32ServoBridge bridge(port, configs);
  fh::TimePoint t{};

  for (std::size_t i = 0; i < 7; i++) {
    port.to_read.push_back(DISARMED_STATUS_OK_FRAME[i]);
  }

  bridge.read(t);
  EXPECT_EQ(bridge.state().link, foxibot::hardware::LinkState::WAITING);

  for (std::size_t i = 7; i < DISARMED_STATUS_OK_FRAME.size(); i++) {
    port.to_read.push_back(DISARMED_STATUS_OK_FRAME[i]);
  }

  bridge.read(t);
  EXPECT_EQ(bridge.state().link, foxibot::hardware::LinkState::ONLINE);
}

TEST(Stm32ServoBridge, CommandAcceptedAfterArmed) {
  fh::ServoConfigs configs;
  configs.fill(fh::ServoConfig{-0.5, 0.5, 90.0, 1.0});
  fh::FakeSerialPort port;
  fh::Stm32ServoBridge bridge(port, configs);
  fh::TimePoint t{};

  arm(bridge, port, t);

  EXPECT_TRUE(bridge.setAngle(2, 0.0));

  t += std::chrono::milliseconds(20);
  EXPECT_TRUE(bridge.write(t));

  EXPECT_EQ(port.written, COMMAND_HALF_FRAME);
}

TEST(Stm32ServoBridge, CommandNotAcceptedBeforeArmed) {
  fh::ServoConfigs configs;
  configs.fill(fh::ServoConfig{-0.5, 0.5, 90.0, 1.0});
  fh::FakeSerialPort port;
  fh::Stm32ServoBridge bridge(port, configs);
  fh::TimePoint t{};

  EXPECT_FALSE(bridge.setAngle(2, 0.0));
}

TEST(Stm32ServoBridge, OnlineAt1000Ms) {
  fh::ServoConfigs configs;
  configs.fill(fh::ServoConfig{-0.5, 0.5, 90.0, 1.0});
  fh::FakeSerialPort port;
  fh::Stm32ServoBridge bridge(port, configs);
  fh::TimePoint t{};

  foxibot::protocol::StatusV1 status{};
  sendStatusV1(port, status);
  bridge.read(t);

  t += std::chrono::milliseconds(1000);

  bridge.read(t);
  EXPECT_EQ(bridge.state().link, foxibot::hardware::LinkState::ONLINE);
}

TEST(Stm32ServoBridge, LostAt1001Ms) {
  fh::ServoConfigs configs;
  configs.fill(fh::ServoConfig{-0.5, 0.5, 90.0, 1.0});
  fh::FakeSerialPort port;
  fh::Stm32ServoBridge bridge(port, configs);
  fh::TimePoint t{};

  foxibot::protocol::StatusV1 status{};
  sendStatusV1(port, status);
  bridge.read(t);

  t += std::chrono::milliseconds(1001);

  bridge.read(t);
  EXPECT_EQ(bridge.state().link, foxibot::hardware::LinkState::LOST);

  EXPECT_FALSE(bridge.write(t));
  EXPECT_TRUE(port.written.empty());
}

TEST(Stm32ServoBridge, LostAfterStatusAfterLost) {
  fh::ServoConfigs configs;
  configs.fill(fh::ServoConfig{-0.5, 0.5, 90.0, 1.0});
  fh::FakeSerialPort port;
  fh::Stm32ServoBridge bridge(port, configs);
  fh::TimePoint t{};

  foxibot::protocol::StatusV1 status{};
  sendStatusV1(port, status);
  bridge.read(t);

  t += std::chrono::milliseconds(1001);

  bridge.read(t);
  EXPECT_EQ(bridge.state().link, foxibot::hardware::LinkState::LOST);

  status.arm_state = foxibot::protocol::ArmState::ARMED;
  sendStatusV1(port, status);
  bridge.read(t);
  EXPECT_EQ(bridge.state().link, foxibot::hardware::LinkState::LOST);
  EXPECT_FALSE(bridge.state().armed);
}

TEST(Stm32ServoBridge, SillOnlineAfter5SOfFault) {
  fh::ServoConfigs configs;
  configs.fill(fh::ServoConfig{-0.5, 0.5, 90.0, 1.0});
  fh::FakeSerialPort port;
  fh::Stm32ServoBridge bridge(port, configs);
  fh::TimePoint t{};

  foxibot::protocol::StatusV1 status{};
  status.watchdog_state = foxibot::protocol::WatchdogState::FAULT;
  sendStatusV1(port, status);
  bridge.read(t);

  t += std::chrono::milliseconds(5000);

  EXPECT_TRUE(bridge.state().fault);
  EXPECT_EQ(bridge.state().link, foxibot::hardware::LinkState::ONLINE);
}

TEST(Stm32ServoBridge, NormalStatusAfterFault) {
  fh::ServoConfigs configs;
  configs.fill(fh::ServoConfig{-0.5, 0.5, 90.0, 1.0});
  fh::FakeSerialPort port;
  fh::Stm32ServoBridge bridge(port, configs);
  fh::TimePoint t{};

  foxibot::protocol::StatusV1 status{};
  status.watchdog_state = foxibot::protocol::WatchdogState::FAULT;
  sendStatusV1(port, status);
  bridge.read(t);
  EXPECT_TRUE(bridge.state().fault);
  EXPECT_FALSE(bridge.setEnabled(true));
}

TEST(Stm32ServoBridge, UnexpectedDisarmedState) {
  fh::ServoConfigs configs;
  configs.fill(fh::ServoConfig{-0.5, 0.5, 90.0, 1.0});
  fh::FakeSerialPort port;
  fh::Stm32ServoBridge bridge(port, configs);
  fh::TimePoint t{};

  arm(bridge, port, t);

  foxibot::protocol::StatusV1 status{};
  status.arm_state = foxibot::protocol::ArmState::DISARMED;
  sendStatusV1(port, status);
  bridge.read(t);

  t += std::chrono::milliseconds(200);
  EXPECT_TRUE(bridge.write(t));

  EXPECT_FALSE(bridge.state().armed);
  EXPECT_EQ(port.written, HEARTBEAT_FRAME);
}

TEST(Stm32ServoBridge, BadCrcIgnored) {
  fh::ServoConfigs configs;
  configs.fill(fh::ServoConfig{-0.5, 0.5, 90.0, 1.0});
  fh::FakeSerialPort port;
  fh::Stm32ServoBridge bridge(port, configs);
  fh::TimePoint t{};

  std::vector<std::uint8_t> bad_frame = DISARMED_STATUS_OK_FRAME;
  bad_frame[12] = 0x00;

  for (const std::uint8_t byte : bad_frame) {
    port.to_read.push_back(byte);
  }

  bridge.read(t);
  EXPECT_EQ(bridge.state().link, foxibot::hardware::LinkState::WAITING);
}
