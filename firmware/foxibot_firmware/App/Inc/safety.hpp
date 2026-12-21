#pragma once

#include <atomic>
#include <cstdint>

#include "foxibot_protocol/messages.hpp"

namespace foxibot::firmware {
constexpr std::_uint32_t WATCHDOG_TIMEOUT_MS = 600;

class Safety {
public:
  Safety();

  void onHeartbeat();
  void onArmState(foxibot::protocol::ArmState ask);
  void onCrcError();
  void onProtocolError(foxibot::protocol::ProtocolErrorCode code, std::uint8_t value);
  void checkWatchdog();
  bool canMove() const;
  const foxibot::protocol::StatusV1 & status() const;

private:
  foxibot::protocol::StatusV1 status_{};
  std::uint32_t lastHeartbeatMs_ = 0;
  bool lastHeartbeatSeen_ = false;
};

}  // namespace foxibot::firmware