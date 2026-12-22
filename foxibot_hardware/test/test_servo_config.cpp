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


#include "foxibot_hardware/servo_config.hpp"
#include "foxibot_math/angles.hpp"
#include "gtest/gtest.h"

namespace fh = foxibot::hardware;

TEST(SERVO_CONFIG, Zero) {
  const fh::ServoConfig config{foxibot::math::degToRad(-45.0), foxibot::math::degToRad(45.0), 90.0,
                               1.0};

  const auto result = fh::toCentidegrees(config, 0.0);

  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(*result, 9000);
}
TEST(SERVO_CONFIG, DirectOrientationAngle) {
  const fh::ServoConfig config{foxibot::math::degToRad(-45.0), foxibot::math::degToRad(45.0), 90.0,
                               1.0};

  const auto result = fh::toCentidegrees(config, foxibot::math::degToRad(30.0));

  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(*result, 12000);
}
TEST(SERVO_CONFIG, InverseOrientationAngle) {
  const fh::ServoConfig config{foxibot::math::degToRad(-45.0), foxibot::math::degToRad(45.0), 90.0,
                               -1.0};

  const auto result = fh::toCentidegrees(config, foxibot::math::degToRad(30.0));

  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(*result, 6000);
}
TEST(SERVO_CONFIG, AngleNotWithinLimits) {
  const fh::ServoConfig config{foxibot::math::degToRad(-45.0), foxibot::math::degToRad(45.0), 90.0,
                               1.0};

  const auto result = fh::toCentidegrees(config, 46.0);

  EXPECT_FALSE(result.has_value());
}
TEST(SERVO_CONFIG, NaN) {
  const fh::ServoConfig config{foxibot::math::degToRad(-45.0), foxibot::math::degToRad(45.0), 90.0,
                               1.0};

  const auto result = fh::toCentidegrees(config, std::numeric_limits<double>::quiet_NaN());

  EXPECT_FALSE(result.has_value());
}
TEST(SERVO_CONFIG, AngleWithinAngleLimitsNotServoLimits) {
  const fh::ServoConfig config{foxibot::math::degToRad(-90.0), foxibot::math::degToRad(90.0), 150.0,
                               1.0};

  const auto result = fh::toCentidegrees(config, 60.0);

  EXPECT_FALSE(result.has_value());
}
TEST(SERVO_CONFIG, CommandFirstLeg) {
  const auto result = fh::toServoId(foxibot::LegId::kFrontLeft, foxibot::JointId::kKnee);

  EXPECT_EQ(result, 2);
}

TEST(SERVO_CONFIG, CommandLastLeg) {
  const auto result = fh::toServoId(foxibot::LegId::kRearRight, foxibot::JointId::kKnee);

  EXPECT_EQ(result, 11);
}
