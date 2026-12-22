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

#include "foxibot_hardware/mock_servo_driver.hpp"
#include "foxibot_hardware/servo_config.hpp"
#include "gtest/gtest.h"

namespace fh = foxibot::hardware;

void arm(fh::MockServoDriver & mock) {
  const fh::TimePoint t{};
  mock.read(t);
  mock.setEnabled(true);
  mock.read(t);

  EXPECT_TRUE(mock.state().armed);
}

TEST(MockServoDriver, RefusesArmingBeforeFirstRead) {
  fh::ServoConfigs configs;                             // le tableau des 12 réglages
  configs.fill(fh::ServoConfig{-0.5, 0.5, 90.0, 1.0});  // le même réglage partout
  fh::MockServoDriver mock(configs);                    // ton faux robot
  const fh::TimePoint t{};

  EXPECT_FALSE(mock.setEnabled(true));
}
TEST(MockServoDriver, RefusesAngleWhenDisarmed) {
  fh::ServoConfigs configs;                             // le tableau des 12 réglages
  configs.fill(fh::ServoConfig{-0.5, 0.5, 90.0, 1.0});  // le même réglage partout
  fh::MockServoDriver mock(configs);                    // ton faux robot
  const fh::TimePoint t{};
  mock.read(t);

  EXPECT_FALSE(mock.setAngle(0, 0.0));
}
TEST(MockServoDriver, ArmsAfterRequestAndRead) {
  fh::ServoConfigs configs;                             // le tableau des 12 réglages
  configs.fill(fh::ServoConfig{-0.5, 0.5, 90.0, 1.0});  // le même réglage partout
  fh::MockServoDriver mock(configs);                    // ton faux robot
  const fh::TimePoint t{};

  arm(mock);
  EXPECT_TRUE(mock.state().armed);
}
TEST(MockServoDriver, DoesNotSendAngleBeforeWrite) {
  fh::ServoConfigs configs;                             // le tableau des 12 réglages
  configs.fill(fh::ServoConfig{-0.5, 0.5, 90.0, 1.0});  // le même réglage partout
  fh::MockServoDriver mock(configs);                    // ton faux robot
  const fh::TimePoint t{};

  arm(mock);
  EXPECT_TRUE(mock.setAngle(2, 0.1));
  EXPECT_FALSE(mock.writtenAngle(2).has_value());
}
TEST(MockServoDriver, SendsAngleOnWrite) {
  fh::ServoConfigs configs;                             // le tableau des 12 réglages
  configs.fill(fh::ServoConfig{-0.5, 0.5, 90.0, 1.0});  // le même réglage partout
  fh::MockServoDriver mock(configs);                    // ton faux robot
  const fh::TimePoint t{};

  arm(mock);
  mock.setAngle(2, 0.1);
  mock.write(t);
  EXPECT_EQ(mock.writtenAngle(2), 0.1);
}
TEST(MockServoDriver, RefusesInvalidServoId) {
  fh::ServoConfigs configs;                             // le tableau des 12 réglages
  configs.fill(fh::ServoConfig{-0.5, 0.5, 90.0, 1.0});  // le même réglage partout
  fh::MockServoDriver mock(configs);                    // ton faux robot
  const fh::TimePoint t{};

  arm(mock);
  EXPECT_FALSE(mock.setAngle(12, 0.0));
}
TEST(MockServoDriver, RefusesAngleOutOfLimits) {
  fh::ServoConfigs configs;                             // le tableau des 12 réglages
  configs.fill(fh::ServoConfig{-0.5, 0.5, 90.0, 1.0});  // le même réglage partout
  fh::MockServoDriver mock(configs);                    // ton faux robot
  const fh::TimePoint t{};

  arm(mock);
  EXPECT_FALSE(mock.setAngle(2, 0.6));
}
TEST(MockServoDriver, DisarmsAfterDisableAndRead) {
  fh::ServoConfigs configs;                             // le tableau des 12 réglages
  configs.fill(fh::ServoConfig{-0.5, 0.5, 90.0, 1.0});  // le même réglage partout
  fh::MockServoDriver mock(configs);                    // ton faux robot
  const fh::TimePoint t{};

  arm(mock);
  mock.setEnabled(false);
  mock.read(t);
  EXPECT_FALSE(mock.state().armed);
  EXPECT_FALSE(mock.setAngle(2, 0.1));
}
TEST(MockServoDriver, RefusesCommandsAfterFault) {
  {
    fh::ServoConfigs configs;                             // le tableau des 12 réglages
    configs.fill(fh::ServoConfig{-0.5, 0.5, 90.0, 1.0});  // le même réglage partout
    fh::MockServoDriver mock(configs);                    // ton faux robot
    const fh::TimePoint t{};

    arm(mock);
    mock.simulateFault();
    EXPECT_FALSE(mock.setAngle(2, 0.1));
    EXPECT_FALSE(mock.setEnabled(true));
  }
}
