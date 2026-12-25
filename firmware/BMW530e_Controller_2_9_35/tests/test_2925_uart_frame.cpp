#include "../BMW_LinPanelUartFrame.h"
#include <cassert>
#include <cstring>
int main(){
  // One known captured panel frame, CRC8 and LIN checksum independently verified.
  uint8_t bytes[12]={0x55,0x08,0x85,0x71,0x00,0xF3,0xFC,0xF8,0xFF,0xFF,0x17,0};
  BmwLin08Frame f{};
  using R=BmwPanelRxResult;
  assert(bmwPanelUartFrame(bytes,11,true,true,false,f)==R::OK);
  assert(bmwLin08Valid(f));assert(f.data[1]==0x71 && f.data[2]==0);
  assert(bmwPanelUartFrame(bytes,11,false,true,false,f)==R::NOT_READY);
  assert(bmwPanelUartFrame(bytes,11,true,false,false,f)==R::EPOCH);
  assert(bmwPanelUartFrame(bytes,11,true,true,true,f)==R::HW_ERROR);
  for(size_t n=0;n<11;n++)assert(bmwPanelUartFrame(bytes,n,true,true,false,f)==R::SIZE);
  assert(bmwPanelUartFrame(bytes,12,true,true,false,f)==R::SIZE);
  assert(bmwPanelUartFrame(bytes,128,true,true,false,f)==R::SIZE);
  bytes[1]=0x49;assert(bmwPanelUartFrame(bytes,11,true,true,false,f)==R::HEADER);bytes[1]=0x08;
  bytes[2]^=1;assert(bmwPanelUartFrame(bytes,11,true,true,false,f)==R::OK && !bmwLin08Valid(f));bytes[2]^=1;
  bytes[10]^=1;assert(bmwPanelUartFrame(bytes,11,true,true,false,f)==R::OK && !bmwLin08Valid(f));bytes[10]^=1;
  memmove(bytes+1,bytes,11);bytes[0]=0;
  assert(bmwPanelUartFrame(bytes,12,true,true,false,f)==R::OK && bmwLin08Valid(f));
  bytes[0]=1;assert(bmwPanelUartFrame(bytes,12,true,true,false,f)==R::SIZE);
  bytes[0]=0;bytes[2]=0x49;assert(bmwPanelUartFrame(bytes,12,true,true,false,f)==R::HEADER);
  // All 14 counter values and real physical button states, with both checksums.
  for(unsigned counter=0x71;counter<=0x7e;counter++)for(unsigned d2=0;d2<256;d2++){
    BmwLin08Frame a={{0,(uint8_t)counter,0,0xf3,0xfc,0xf8,0xff,0xff},0};
    a=bmwLin08WithD2(a,(uint8_t)d2);
    uint8_t packet[11]={0x55,0x08};memcpy(packet+2,a.data,8);packet[10]=a.lin_checksum;
    assert(bmwPanelUartFrame(packet,11,true,true,false,f)==R::OK && bmwLin08Valid(f));
    assert(f.data[1]==counter && f.data[2]==d2);
  }
}
