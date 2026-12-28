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

#include <fcntl.h>  // open(), O_RDWR, O_NOCTTY, O_NONBLOCK
#include <termios.h>  // struct termios, tcgetattr(), tcsetattr(), cfmakeraw(), cfsetispeed(), cfsetospeed(), B115200
#include <unistd.h>  // read(), write(), close()

#include <cerrno>  // errno, EAGAIN, EINTR
#include <cstddef>
#include <cstdint>
#include <cstring>  // std::strerror(), pour un message d'erreur lisible
#include <string>

#include "interfaces/serial_interface.hpp"

namespace foxibot::hardware {

class PosixSerialPort : public SerialInterface {
public:
  PosixSerialPort() = default;
  ~PosixSerialPort() override;

  PosixSerialPort(const PosixSerialPort &) = delete;
  PosixSerialPort & operator=(const PosixSerialPort &) = delete;

  bool open(const std::string & path);
  void close();
  bool isOpen() const;

  std::size_t read(std::uint8_t * data, std::size_t capacity) override;
  bool write(const std::uint8_t * data, std::size_t size) override;

private:
  int fd_ = -1;
};
}  // namespace foxibot::hardware
