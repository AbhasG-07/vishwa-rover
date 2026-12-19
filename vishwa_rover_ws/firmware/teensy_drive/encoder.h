// Quadrature encoder acquisition for six channels (Teensy 4.1).
// ISRs only update volatile counters; all floating point and RPM work happens
// in loop context. Snapshots are taken with interrupts briefly disabled.
#pragma once

#include <stdint.h>

class EncoderBank {
 public:
  void begin();
  // Call once per feedback period. Updates measured_rpm (logical: + = forward)
  // and returns the mask of channels with a configured, valid encoder.
  uint8_t updateSpeeds(uint32_t now_ms, int16_t measured_rpm[6], int32_t raw_counts[6]);
  uint8_t configuredMask() const { return configured_mask_; }
  uint8_t validMask() const { return valid_mask_; }

 private:
  static void isr0();
  static void isr1();
  static void isr2();
  static void isr3();
  static void isr4();
  static void isr5();
  static void handle(uint8_t channel);
  void snapshot(int32_t out[6]);

  static EncoderBank *instance_;
  volatile int32_t counts_[6] = {0, 0, 0, 0, 0, 0};
  int32_t last_counts_[6] = {0, 0, 0, 0, 0, 0};
  int32_t counts_per_rev_[6] = {0, 0, 0, 0, 0, 0};
  bool invert_[6] = {false, false, false, false, false, false};
  uint32_t last_update_ms_ = 0;
  uint8_t configured_mask_ = 0;
  uint8_t valid_mask_ = 0;
};
