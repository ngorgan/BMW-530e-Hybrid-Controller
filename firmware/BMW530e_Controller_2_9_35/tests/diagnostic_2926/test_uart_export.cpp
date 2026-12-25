#include <cstdio>
#include <cassert>
#include <string>
#include <iostream>
#include <vector>
#include "BMW_Lin08RawCapture.h"
static BmwLin08RawQueue lin08RawQueue;
static bool linPanelUartReady=true;
static uint32_t lin08HeadCount=123,lin08CaptureOverwritten=2,linPanelUartResults[6]={100,0,2,3,4,5};
static uint32_t linPanelUartSnapshots[5]={100,2,3,4,5},linPanelUartSnapshotMaxAge=8000,linPanelUartFlagCounts[4]={1,2,3,4};
static const char* FW_VERSION="2.9.28";
static const char* NET_TELEMETRY_TOPIC="bmw/esp/telemetry";
static uint32_t now=500;
static uint32_t millis(){return now;}
struct PubSubClient{bool connected(){return true;} bool publish(const char*,const char* p,bool){std::cout<<p<<'\n';return true;}};
#include "BMW_Lin08RawExport.h"
int main(){auto&r=lin08RawQueue.reserve();r.n=160;r.header=r.ms=r.age=r.response=r.context=r.overwritten=r.overruns=r.attempts=r.injected=0xffffffffu;for(auto&e:r.edges)e=11301;for(auto&b:r.bytes)b=255;for(auto&b:r.uartBytes)b=255;r.uartFlags=0xffffffffu;r.uartCount=12;r.uartResult=5;lin08RawQueue.commit(3,0);PubSubClient m;lin08RawNetworkTick(m);assert(lin08RawQueue.peek());now=1000;lin08RawNetworkTick(m);assert(!lin08RawQueue.peek());now=16000;lin08RawNetworkTick(m);}
