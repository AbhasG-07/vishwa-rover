// VISHWA ESP32 science-module configuration.
//
// ALL hardware-dependent settings live here. Values marked PLACEHOLDER must be
// checked against the real ESP32 board, servo datasheet, relay board and pump
// power circuit before connecting loads. Default pins are -1 (unconfigured):
// nothing is energised and channels report UNCONFIGURED.
#pragma once

#include <stdint.h>

namespace vishwa_config {

#define VISHWA_ESP32_FIRMWARE_VERSION "1.0.0"

// ---------------------------------------------------------------------------
// Serial / timing
// ---------------------------------------------------------------------------
constexpr uint32_t SERIAL_BAUD = 115200;  // Must match esp32_bridge.yaml.
constexpr uint32_t SERVO_UPDATE_PERIOD_MS = 10;    // 100 Hz trajectory/LEDC update.
constexpr uint32_t STATUS_PERIOD_MS = 100;         // 10 Hz servo + pump status.
constexpr uint32_t HEARTBEAT_PERIOD_MS = 100;      // 10 Hz heartbeat.
constexpr uint16_t SERIAL_BYTES_PER_LOOP = 128;

// Link watchdog (any valid, fully validated frame refreshes it). On timeout all
// pumps are de-energised immediately and the latch requires RESET_FAULT.
constexpr uint16_t WATCHDOG_TIMEOUT_MS = 500;

// ---------------------------------------------------------------------------
// Servos (3 channels; channel count is vishwa::SERVO_COUNT in serial_protocol.h)
// ---------------------------------------------------------------------------
constexpr uint8_t SERVO_PRESET_COUNT = 3;

// PLACEHOLDER GPIO numbers. Use pins that are safe at boot on your ESP32 board
// and are not shared with flash (GPIO 6..11), UART0 (GPIO 1/3), etc.
constexpr int8_t SERVO_PINS[3] = {-1, -1, -1};

// PLACEHOLDER mechanical limits. Measure each mechanism and choose limits that
// avoid stalls/collisions. Direct angle commands outside these limits are
// rejected by firmware (and earlier by science_controller).
constexpr float SERVO_MIN_DEG[3] = {10.0f, 10.0f, 10.0f};
constexpr float SERVO_MAX_DEG[3] = {170.0f, 170.0f, 170.0f};
constexpr float SERVO_SAFE_DEG[3] = {90.0f, 90.0f, 90.0f};

// PLACEHOLDER presets: [servo index][preset 0..2]. Every value must lie within
// that servo's min/max. Keep in sync with the labels documented for teleop.
constexpr float SERVO_PRESETS_DEG[3][SERVO_PRESET_COUNT] = {
    {45.0f, 90.0f, 135.0f},
    {45.0f, 90.0f, 135.0f},
    {45.0f, 90.0f, 135.0f},
};

// PLACEHOLDER pulse range and motion speed from the servo datasheet. 500..2500
// microseconds is a common range, NOT a universal truth; verify before use.
constexpr uint16_t SERVO_PULSE_MIN_US = 500;
constexpr uint16_t SERVO_PULSE_MAX_US = 2500;
constexpr uint32_t SERVO_PWM_FREQUENCY_HZ = 50;
constexpr uint8_t SERVO_PWM_RESOLUTION_BITS = 14;  // LEDC resolution
constexpr float SERVO_MAX_SPEED_DEG_PER_S[3] = {120.0f, 120.0f, 120.0f};

// On communication loss, move servos to SERVO_SAFE_DEG when true; when false
// hold the last commanded position. Emergency stop ALWAYS commands safe angles.
constexpr bool SERVO_SAFE_ON_LINK_LOSS = true;

// ---------------------------------------------------------------------------
// Pumps (5 channels via relays; channel count is vishwa::PUMP_COUNT in serial_protocol.h)
// ---------------------------------------------------------------------------
// PLACEHOLDER relay GPIOs. -1 = unconfigured (channel always OFF, command rejected).
constexpr int8_t PUMP_RELAY_PINS[5] = {-1, -1, -1, -1, -1};
// true: GPIO HIGH energises the relay/pump; false: GPIO LOW energises it.
// This describes the relay module input. The relay contact side must be
// electrically isolated from the ESP32; see docs/HARDWARE_CONNECTIONS.md.
constexpr bool PUMP_RELAY_ACTIVE_HIGH[5] = {true, true, true, true, true};

// Pumps are NEVER energised in setup()/begin(). All channels are written to
// their inactive level before pinMode(OUTPUT), then remain OFF until an
// explicit ON command arrives in ACTIVE state.

}  // namespace vishwa_config
