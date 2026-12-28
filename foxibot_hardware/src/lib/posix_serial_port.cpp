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

#include "foxibot_hardware/posix_serial_port.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

namespace foxibot::hardware {

PosixSerialPort::~PosixSerialPort() {
  ::close(fd_);
  fd_ = -1;
}

bool PosixSerialPort::open(const std::string & path) {
  if (fd_ != -1) {
    ::close(fd_);
  }
  fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    return false;
  }
  struct termios infos{};
  if (::tcgetattr(fd_, &infos) != 0) {
    close();
    return false;
  }
  cfmakeraw(&infos);
  infos.c_cflag |= CLOCAL | CREAD;
  cfsetispeed(&infos, B115200);
  cfsetospeed(&infos, B115200);
  if (tcsetattr(fd_, TCSANOW, &infos) != 0) {
    close();
    return false;
  }
  tcflush(fd_, TCIOFLUSH);
  return true;
}

void PosixSerialPort::close() {
  if (fd_ != -1) {
    ::close(fd_);
    fd_ = -1;
  }
}

std::size_t PosixSerialPort::read(std::uint8_t * data, std::size_t capacity) {
  if (fd_ == -1) {
    ::close(fd_);
    return 0;
  }
  ssize_t read = ::read(fd_, data, capacity);
  if (read < 0) {
    return 0;
  }
  return static_cast<std::size_t>(read);
}

bool PosixSerialPort::write(const std::uint8_t * data, std::size_t size) {
  if (fd_ == -1) {
    return false;
  }
  ssize_t written = ::write(fd_, data, size);
  if (written > 0 && static_cast<std::size_t>(written) == size) {
    return true;
  }
  return false;
}

bool PosixSerialPort::isOpen() const { return fd_ != -1; }
}  // namespace foxibot::hardware
