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

#include <stdint.h>

#include <atomic>
#include <chrono>
#include <functional>

#include "foxibot_hardware/interfaces/servo_interface.hpp"

namespace foxibot::hardware {
inline constexpr std::chrono::milliseconds kCyclePeriod{20};

class HardwareManager {
public:
  using UpdateFunction = std::function<void(ServoInterface &, TimePoint)>;

  HardwareManager(ServoInterface & driver, UpdateFunction update);

  bool runOnce(TimePoint now);               // un seul cycle
  void run(const std::atomic<bool> & stop);  // boucle jusqu'à ce que stop soit vrai
  std::uint32_t overrunCount() const;        // nombre de cycles trop longs

private:
  ServoInterface & driver_;
  UpdateFunction update_;
  std::uint32_t overrun_count_ = 0;
};

}  // namespace foxibot::hardware
