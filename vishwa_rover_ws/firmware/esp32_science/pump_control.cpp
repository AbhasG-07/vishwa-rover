#include "pump_control.h"

#include <Arduino.h>

#include "config.h"

using namespace vishwa;
using namespace vishwa_config;

namespace {
int inactiveLevel(uint8_t index) { return PUMP_RELAY_ACTIVE_HIGH[index] ? LOW : HIGH; }
int activeLevel(uint8_t index) { return PUMP_RELAY_ACTIVE_HIGH[index] ? HIGH : LOW; }
bool hasPin(uint8_t index) { return index < PUMP_COUNT && PUMP_RELAY_PINS[index] >= 0; }
}  // namespace

void PumpControl::begin() {
  configured_mask_ = 0;
  on_mask_ = 0;
  relay_mask_ = 0;
  for (uint8_t i = 0; i < PUMP_COUNT; ++i) {
    configured_[i] = false;
    if (!hasPin(i)) continue;
    const uint8_t pin = static_cast<uint8_t>(PUMP_RELAY_PINS[i]);
    // Write the inactive level BEFORE enabling the output driver, so the relay
    // cannot glitch on during boot for either polarity.
    digitalWrite(pin, inactiveLevel(i));
    pinMode(pin, OUTPUT);
    digitalWrite(pin, inactiveLevel(i));
    configured_[i] = true;
    configured_mask_ |= static_cast<uint8_t>(1u << i);
  }
  // Every configured relay was written to its inactive level above; on_mask_
  // mirrors the read-back relay_mask_ so a wiring/polarity fault is visible
  // rather than silently reported as OFF.
  refreshMasks();
}

void PumpControl::setRelayRaw(uint8_t index, bool on) {
  if (index >= PUMP_COUNT || !configured_[index]) return;
  digitalWrite(static_cast<uint8_t>(PUMP_RELAY_PINS[index]), on ? activeLevel(index) : inactiveLevel(index));
}

void PumpControl::refreshMasks() {
  uint8_t relay = 0;
  for (uint8_t i = 0; i < PUMP_COUNT; ++i) {
    if (!configured_[i]) continue;
    // Read back the output pad level, then translate through the configured
    // polarity. This reports the actual MCU output state, not a desired state.
    const bool level_high = digitalRead(static_cast<uint8_t>(PUMP_RELAY_PINS[i])) == HIGH;
    const bool energised = PUMP_RELAY_ACTIVE_HIGH[i] ? level_high : !level_high;
    if (energised) relay |= static_cast<uint8_t>(1u << i);
  }
  relay_mask_ = relay;
  on_mask_ = relay;
}

bool PumpControl::setPump(uint8_t index, bool on) {
  if (index >= PUMP_COUNT || !configured_[index]) return false;
  setRelayRaw(index, on);
  refreshMasks();
  return true;
}

void PumpControl::allOff() {
  for (uint8_t i = 0; i < PUMP_COUNT; ++i) {
    if (configured_[i]) setRelayRaw(i, false);
  }
  refreshMasks();
  on_mask_ = 0;
}

bool PumpControl::command(const PumpCommandPayload &command) {
  if (command.action == PUMP_ACTION_ALL_OFF) {
    allOff();
    return true;
  }
  if (command.pump_id < 1 || command.pump_id > PUMP_COUNT) return false;
  if (command.action != PUMP_ACTION_ON && command.action != PUMP_ACTION_OFF) return false;
  return setPump(static_cast<uint8_t>(command.pump_id - 1), command.action == PUMP_ACTION_ON);
}

void PumpControl::fillStatus(uint32_t uptime_ms, PumpStatusPayload &status) const {
  status.timestamp_ms = uptime_ms;
  status.on_mask = on_mask_;
  status.relay_mask = relay_mask_;
  status.configured_mask = configured_mask_;
  status.fault_mask = 0;
  for (uint8_t i = 0; i < PUMP_COUNT; ++i) {
    if (!configured_[i]) status.fault_mask |= static_cast<uint8_t>(1u << i);
  }
}
