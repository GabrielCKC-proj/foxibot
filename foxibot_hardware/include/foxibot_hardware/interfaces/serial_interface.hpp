#pragma once

#include <cstddef>
#include <cstdint>

namespace foxibot::hardware {

class SerialInterface {
public:
  virtual ~SerialInterface() = default;

  /// Reads at most capacity bytes into data. Never blocks.
  /// Returns the number of bytes read, 0 if nothing is available.
  virtual std::size_t read(std::uint8_t * data, std::size_t capacity) = 0;

  /// Returns true only if all bytes were sent.
  virtual bool write(const std::uint8_t * data, std::size_t size) = 0;
};
}  // namespace foxibot::hardware
