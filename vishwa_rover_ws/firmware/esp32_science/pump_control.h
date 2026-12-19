// Five-channel relay/pump output control. No pump is ever energised by begin().
// Relays are driven through a relay board; pumps must be powered from a
// separate, properly fused supply with flyback protection and electrical
// isolation from the ESP32 (see docs/HARDWARE_CONNECTIONS.md).
#pragma once

#include <stdint.h>

#include "serial_protocol.h"

class PumpControl {
 public:
  void begin();
  // Returns false for an unconfigured channel or invalid action. ALL_OFF always
  // switches every configured relay to the inactive state.
  bool command(const vishwa::PumpCommandPayload &command);
  bool setPump(uint8_t index, bool on);
  void allOff();
  void fillStatus(uint32_t uptime_ms, vishwa::PumpStatusPayload &status) const;
  uint8_t configuredMask() const { return configured_mask_; }
  uint8_t onMask() const { return on_mask_; }

 private:
  void setRelayRaw(uint8_t index, bool on);
  void refreshMasks();

  bool configured_[vishwa::PUMP_COUNT] = {false, false, false, false, false};
  uint8_t configured_mask_ = 0;
  uint8_t on_mask_ = 0;
  uint8_t relay_mask_ = 0;
};
