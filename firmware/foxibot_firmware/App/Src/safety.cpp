#include "safety.hpp"

#include "foxibot_protocol/messages.hpp"
#include "main.h"
#include "stm32l4xx_hal.h"

namespace foxibot::firmware {
Safety::Safety() {
  status_.arm_state = foxibot::protocol::ArmState::DISARMED;
  status_.watchdog_state = foxibot::protocol::WatchdogState::OK;
}

void Safety::onHeartbeat() {
  lastHeartbeatMs_ = HAL_GetTick();
  lastHeartbeatSeen_ = true;
}

void Safety::onArmState(foxibot::protocol::ArmState ask) {
  if (status_.watchdog_state == foxibot::protocol::WatchdogState::FAULT) {
    return;
  }
  if (ask == foxibot::protocol::ArmState::ARMED && !lastHeartbeatSeen_) {
    return;
  } else {
    status_.arm_state = ask;
  }
}
bool Safety::checkWatchdog() {
  if (!lastHeartbeatSeen_ || status_.watchdog_state == foxibot::protocol::WatchdogState::FAULT) {
    return false;
  }
  if (HAL_GetTick() - lastHeartbeatMs_ > WATCHDOG_TIMEOUT_MS) {
    status_.watchdog_state = foxibot::protocol::WatchdogState::FAULT;
    status_.arm_state = protocol::ArmState::DISARMED;
    return true;
  }
  return false;
}
void Safety::onCrcError() { status_.crc_error_count++; }
void Safety::onProtocolError(foxibot::protocol::ProtocolErrorCode code, std::uint8_t value) {
  if (status_.protocol_error_count <255){
    status_.protocol_error_count++;
  }
  status_.protocol_error_code = code;
  status_.protocol_error_value = value;
}
bool Safety::canMove() const {
  return status_.arm_state == protocol::ArmState::ARMED &&
         status_.watchdog_state == protocol::WatchdogState::OK;
}
const foxibot::protocol::StatusV1 & Safety::status() const { return status_; }
}  // namespace foxibot::firmware