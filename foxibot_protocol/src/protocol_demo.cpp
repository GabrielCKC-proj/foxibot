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
