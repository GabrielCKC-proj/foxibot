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

#include "foxibot_hardware/hardware_manager.hpp"

#include <thread>

namespace foxibot::hardware {
HardwareManager::HardwareManager(ServoInterface & driver, UpdateFunction update)
    : driver_(driver), update_(update) {}

bool HardwareManager::runOnce(TimePoint now) {
  driver_.read(now);
  if (update_) {
    update_(driver_, now);
  }
  return driver_.write(now);
}

void HardwareManager::run(const std::atomic<bool> & stop) {
  TimePoint next = std::chrono::steady_clock::now();
  while (!stop) {
    runOnce(std::chrono::steady_clock::now());
    next += kCyclePeriod;
    if (next < std::chrono::steady_clock::now()) {
      overrun_count_++;
      next = std::chrono::steady_clock::now();
    }
    std::this_thread::sleep_until(next);
  }
}

std::uint32_t HardwareManager::overrunCount() const { return overrun_count_; }

}  // namespace foxibot::hardware
