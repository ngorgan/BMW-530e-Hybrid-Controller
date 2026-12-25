#pragma once
// 2.7.22 Experimental, passive BMW 0x0A5 gearbox torque candidate.
// G29 decoding applied to G30 experimentally, not a validated physical torque sensor.
// This is used for accounting ONLY; never for vehicle/LIN decisions.
#include <stdint.h>
#include <math.h>
static inline float bmwGearboxTorqueNm(uint8_t byte3, uint8_t byte4) {
  const uint16_t raw12 = (uint16_t)(((uint16_t)(byte3 >> 4) | ((uint16_t)byte4 << 4)) & 0x0FFFU);
  return (float)raw12 * 0.5f - 1023.5f;
}
