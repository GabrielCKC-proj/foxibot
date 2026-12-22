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


#include <iomanip>
#include <iostream>

#include "foxibot_protocol/crc.hpp"
#include "foxibot_protocol/framing.hpp"
#include "foxibot_protocol/messages.hpp"

namespace fp = foxibot::protocol;

int main(void) {
  std::cout << "ENCODER COMMAND" << std::endl;
  fp::ServoCommandV1 command{9, 0, 9000};
  std::uint8_t frame[10]{};

  std::size_t size = fp::encoder(command, frame, sizeof(frame));
  std::cout << "Frame size : " << size << std::endl;

  // Decoding verifying the result
  std::cout << "Frame : ";
  for (std::size_t i = 0; i < size; i++) {
    std::cout << std::hex << std::setw(2) << std::uppercase << std::setfill('0')
              << static_cast<int>(frame[i]) << " ";
  }
  std::cout << std::endl;

  std::uint16_t crc = fp::crc_16(frame + 1, size - 3);
  std::cout << "CRC Calculated : " << crc << std::endl;

  return 0;
}
