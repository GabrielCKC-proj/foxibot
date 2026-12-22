#pragma once
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <vector>

#include "foxibot_hardware/interfaces/serial_interface.hpp"

namespace foxibot::hardware {

class FakeSerialPort : public SerialInterface {
public:
  std::size_t read(std::uint8_t * data, std::size_t capacity) override {
    const std::size_t n_bytes = std::min(to_read.size(), capacity);
    for (std::size_t i = 0; i < n_bytes; i++) {
      data[i] = to_read.front();
      to_read.pop_front();
    }
    return n_bytes;
  }

  bool write(const std::uint8_t * data, std::size_t size) override {
    for (std::size_t i = 0; i < size; i++) {
      written.push_back(data[i]);
    }
    return true;
  }

  std::deque<std::uint8_t> to_read;
  std::vector<std::uint8_t> written;
};
}  // namespace foxibot::hardware
