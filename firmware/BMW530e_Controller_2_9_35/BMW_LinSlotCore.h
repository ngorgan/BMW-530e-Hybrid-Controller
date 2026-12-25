#pragma once
// Pure, deterministic LIN PID 0x49 helpers. No ESP-IDF dependencies.
#include <stdint.h>
#include <stddef.h>
struct LinSlotEdge { uint32_t us; uint8_t level; };
static inline __attribute__((always_inline)) uint8_t linSlotChecksum(uint8_t mode) {
  unsigned sum = 0x49u + 0x30u + (unsigned)mode;
  sum = (sum & 255u) + (sum >> 8);
  return (uint8_t)(~sum);
}
static inline bool linSlotValidMode(uint8_t mode) {
  return mode == 0x03 || mode == 0x23 || mode == 0x43 || mode == 0x63;
}
// Decode a 3-byte 19200-8N1 panel response from actual physical GPIO edges.
// Timestamps must come from a monotonic timer, NOT reconstructed UART FIFO times.
// Edges start after the PID stop-bit rise; initial line state is recessive/high.
static inline uint8_t linSlotAt(const LinSlotEdge* edges, size_t n, uint32_t time) {
  uint8_t level=1;
  for (size_t i=0;i<n && (int32_t)(edges[i].us-time)<=0;++i)
    level=edges[i].level;
  return level;
}
static inline bool linSlotDecodePanel(const LinSlotEdge* e,size_t n,uint8_t out[3]) {
  if(n < 5 || n > 80) return false;
  size_t next=0;
  for(unsigned k=0;k<3;++k) {
    while(next<n && e[next].level!=0) ++next;
    if(next>=n) return false;
    const uint32_t start=e[next].us;
    // Validate middle of START bit.
    if(linSlotAt(e,n,start+26)!=0) return false;
    uint8_t b=0;
    for(unsigned bit=0;bit<8;++bit) {
      // Center of data bit at (1.5+bit)*1e6/19200 us.
      uint32_t center=start+(uint32_t)((((uint64_t)(2*bit+3)*1000000ULL)+19200ULL)/(2*19200ULL));
      if(linSlotAt(e,n,center)) b|=(uint8_t)(1U<<bit);
    }
    uint32_t stopCenter=start+(uint32_t)((19ULL*1000000ULL+19200ULL)/(2*19200ULL));
    if(linSlotAt(e,n,stopCenter)!=1) return false;
    out[k]=b;
    // Ignore transitions inside current byte. Next falling edge must occur
    // after stop bit starts (9 bit-times) and after current stop center.
    while(next<n && (int32_t)(e[next].us-(start+495U))<0) ++next;
  }
  return out[0]==0x30 && linSlotValidMode(out[1]) && out[2]==linSlotChecksum(out[1]);
}
