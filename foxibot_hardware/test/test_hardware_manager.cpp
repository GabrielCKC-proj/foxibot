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

#include <thread>

#include "foxibot_hardware/hardware_manager.hpp"
#include "foxibot_hardware/mock_servo_driver.hpp"
#include "foxibot_hardware/servo_config.hpp"
#include "gtest/gtest.h"

namespace fh = foxibot::hardware;

TEST(HardwareManager, TestRunCycle) {
  fh::ServoConfigs configs;
  configs.fill(fh::ServoConfig{-0.5, 0.5, 90.0, 1.0});
  fh::MockServoDriver mock(configs);
  fh::HardwareManager::UpdateFunction update = [&](fh::ServoInterface & servos, fh::TimePoint) {
    if (!servos.state().armed) {
      servos.setEnabled(true);
    } else {
      servos.setAngle(2, 0.2);
    }
  };

  fh::HardwareManager manager(mock, update);

  for (int i = 0; i < 3; i++) {
    manager.runOnce(std::chrono::steady_clock::now());
  }
  EXPECT_EQ(mock.writtenAngle(2), 0.2);
}
TEST(HardwareManager, TestUpdateEmpty) {
  fh::ServoConfigs configs;
  configs.fill(fh::ServoConfig{-0.5, 0.5, 90.0, 1.0});
  fh::MockServoDriver mock(configs);

  fh::HardwareManager manager(mock, nullptr);
  manager.runOnce(std::chrono::steady_clock::now());

  EXPECT_FALSE(mock.writtenAngle(2).has_value());
}
TEST(HardwareManager, TestFrequency) {
  fh::ServoConfigs configs;
  configs.fill(fh::ServoConfig{-0.5, 0.5, 90.0, 1.0});
  fh::MockServoDriver mock(configs);

  int i = 0;
  std::atomic<bool> stop{false};

  fh::HardwareManager::UpdateFunction update = [&](fh::ServoInterface &, fh::TimePoint) {
    i++;
    if (i == 25) {
      stop = true;
    }
  };

  fh::HardwareManager manager(mock, update);
  const auto debut = std::chrono::steady_clock::now();
  manager.run(stop);
  const auto fin = std::chrono::steady_clock::now();
  EXPECT_GE(fin - debut, std::chrono::milliseconds(400));
}
TEST(HardwareManager, TestOverrunCount) {
  fh::ServoConfigs configs;
  configs.fill(fh::ServoConfig{-0.5, 0.5, 90.0, 1.0});
  fh::MockServoDriver mock(configs);

  int i = 0;
  std::atomic<bool> stop{false};

  fh::HardwareManager::UpdateFunction update = [&](fh::ServoInterface &, fh::TimePoint) {
    i++;
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    if (i == 5) {
      stop = true;
    }
  };

  fh::HardwareManager manager(mock, update);
  manager.run(stop);
  EXPECT_GE(manager.overrunCount(), 1);
}
