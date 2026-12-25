#pragma once
// BMW530e / Shadow: PID 0x08 protocol utilities, validated against recorded captures.
// Pure C++ with no ESP32 includes. THIS FILE DOES NOT TRANSMIT TO LIN.
// The meanings of D2 bits are hypotheses; not authorization to inject them.
#include <stdint.h>
#include <stddef.h>
#include <string.h>

struct BmwLin08Frame { uint8_t data[8]; uint8_t lin_checksum; };

static inline uint8_t bmwLin08Crc8(const uint8_t* sevenBytes) {
  uint8_t crc=0;
  for (unsigned n=0;n<7;n++) {
    crc^=sevenBytes[n];
    for(unsigned k=0;k<8;k++)
      crc=(crc & 0x80u) ? (uint8_t)((crc<<1)^0x1Du) : (uint8_t)(crc<<1);
  }
  // Empirical final XOR for both captures, not necessarily the original ECU specification.
  return (uint8_t)(crc ^ 0xE0u);
}

static inline uint8_t bmwLinEnhancedChecksum(uint8_t protectedPid, const uint8_t* data, size_t len) {
  uint16_t sum=protectedPid;
  for(size_t i=0;i<len;i++) {
    sum=(uint16_t)(sum+data[i]);
    sum=(uint16_t)((sum&0xFFu)+(sum>>8));
  }
  return (uint8_t)(~sum);
}

static inline bool bmwLin08Valid(const BmwLin08Frame& f) {
  return f.data[0]==bmwLin08Crc8(&f.data[1]) &&
    f.lin_checksum==bmwLinEnhancedChecksum(0x08u,f.data,8);
}

static inline BmwLin08Frame bmwLin08WithD2(const BmwLin08Frame& templateFrame,uint8_t d2) {
  BmwLin08Frame f=templateFrame;
  f.data[2]=d2;
  f.data[0]=bmwLin08Crc8(&f.data[1]);
  f.lin_checksum=bmwLinEnhancedChecksum(0x08u,f.data,8);
  return f;
}

// Observed life counter sequence 0x71..0x7E (14 values).
// Returns zero if counter was not observed in the regular sequence.
static inline uint8_t bmwLin08NextLifeCounter(uint8_t current) {
  if(current<0x71u || current>0x7Eu)return 0;
  return current==0x7Eu ? 0x71u : (uint8_t)(current+1);
}

// D2 grouping is observational, NOT a proven button-down / button-up semantics.
static constexpr uint8_t BMW_LIN08_SPORT_A=0x08;
static constexpr uint8_t BMW_LIN08_SPORT_B=0x04;
static constexpr uint8_t BMW_LIN08_COMFORT_A=0x20;
static constexpr uint8_t BMW_LIN08_COMFORT_B=0x10;
static constexpr uint8_t BMW_LIN08_ECO_A=0x80;
static constexpr uint8_t BMW_LIN08_ECO_B=0x40;
