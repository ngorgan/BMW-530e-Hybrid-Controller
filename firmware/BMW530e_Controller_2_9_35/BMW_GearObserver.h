#pragma once
// Shadow 2.7.30: passive candidate BMW K-CAN4 0x3F9, B6 low nibble.
// Value is the CAN-reported gear; target vs mechanically engaged is not
// independently validated. Never used to control LIN or transmission.
#include <stdint.h>
static inline int8_t bmwGearCandidate(uint8_t b6) {
  const int code=(int)(b6&0x0FU)-4;
  return (code>=1 && code<=8) ? (int8_t)code : (int8_t)-1;
}
