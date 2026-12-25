#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include "../BMW_CanObservers.h"
static void frame(BmwCanObservers& o,uint32_t id,std::initializer_list<uint8_t> bytes,uint32_t ms){
  uint8_t b[8]={};unsigned n=0;for(auto v:bytes)b[n++]=v;
  o.onFrame(id,b,(uint8_t)n,ms);
}
int main(){
  BmwCanObservers o;
  // Real 17:52 captured raw data: 0x2CA B0 0x5D -> 6.5 C, as BMW displayed.
  frame(o,0x2CA,{0x5D,0x63},1000);
  assert(o.ambient.raw==0x5D && o.ambient.c==6.5f);
  // Real 0x3F9 at 17:52: B4 0x9E -> 110C; B5 0x9C ->108C.
  frame(o,0x3F9,{0x0D,0xF5,0x08,0x3C,0x9E,0x9C,0x35,0x52},1500);
  assert(o.coolant.c==110.0f && o.oil.c==108.0f);
  assert(o.ambient.fresh(11000) && !o.ambient.fresh(11001));
  // Fuel raw is first a baseline, never incorrectly added to consumption.
  frame(o,0x2C4,{0xF0,0xFF},2000);
  assert(o.fuelTotalUl==0 && o.fuelRaw==65520);
  // Modulo-65536 wrap, new value 0x0010 => 32 uL difference.
  frame(o,0x2C4,{0x10,0x00},2100);
  assert(o.fuelTotalUl==32 && o.fuelRaw==16);
  // Normal incremental frames for 10-second l/h smoothing.
  for(int i=1;i<=30;++i){
    const uint16_t raw=(uint16_t)(16+i*100);
    frame(o,0x2C4,{(uint8_t)raw,(uint8_t)(raw>>8)},2100+i*100);
  }
  assert(o.fuelTotalUl==3032);
  assert(std::isfinite(o.fuelLph10s(5100)) && o.fuelLph10s(5100)>3.0f);
  // Suspicious 6119-uL batch can be observed but is flagged.
  const uint16_t jumped=(uint16_t)(3016+6119);
  frame(o,0x2C4,{(uint8_t)jumped,(uint8_t)(jumped>>8)},5200);
  assert(o.fuelAnomalies==1);
  assert(o.fuelTotalUl==9151);
  // An impossible reset/jump is NOT added to consumption.
  frame(o,0x2C4,{0x00,0x00},5300);
  assert(o.fuelAnomalies==2 && o.fuelTotalUl==9151);
  // Missing frames break the rate window and never invent fuel.
  frame(o,0x2C4,{0x20,0x00},9301);
  assert(o.fuelGaps==1 && !std::isfinite(o.fuelLph10s(9301)));
  assert(!o.fuelFresh(12302));
  // Non-target CAN messages do not affect observed results.
  const uint64_t prev=o.fuelTotalUl;
  frame(o,0x1A1,{0,0,0,0,0},9400);
  assert(o.fuelTotalUl==prev);
  std::cout<<"PASS 2.7.5 passive CAN temps and fuel raw/wrap/batch/reset/gaps/freshness"<<std::endl;
}
