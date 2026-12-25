"""Compile the actual 2.9.35 RPM switch cases and expiration function with host stubs."""
from pathlib import Path
import re, subprocess, tempfile
root=Path(__file__).resolve().parents[1]
ino=(root/'BMW530e_Controller_2_9_35.ino').read_text()
a=(root/'BMW_AutoLin.h').read_text()
t=(root/'BMW_LogicTrace.h').read_text()
n=(root/'BMW_Networking.h').read_text()
f3=ino.split('    case 0x0F3: {',1)[1].split('    case 0x199:',1)[0]
a5=ino.split('    case 0x0A5: {',1)[1].split('    default:',1)[0]
expiry=ino.split('static void expireStaleRpm(',1)[1].split('\nvoid expireStaleSignals',1)[0]
constant=re.search(r'static constexpr uint32_t FRESH_RPM_MS = \d+;',ino).group()
assert '500;' in constant
assert f3.strip()=='// Diagnostic reception counter ONLY. F3 never supplies or refreshes RPM.\n      ++rxRpmF3;\n      break;\n    }'
assert len(re.findall(r'lastRpmOk\s*=(?!=)',ino))==2 # definition and A5 update
assert ino.count('car.rpmValid = true;')==1
assert 'car.rpmValid = true;' in a5
assert 'if (!car.speedValid || !car.socValid || !car.odoValid ||\n      !car.rpmValid)' in ino
assert '!linTraceActive && !linTraceBuffered() && rpmFresh;' in ino
assert 'r.rxRpm=rxRpmA5;' in t and 'r.rpm=car.rpmValid?(float)car.rpm:NAN;' in t
assert 'car.odoValid && car.rpmValid)?1:0' in t
assert 'car.odoValid && car.rpmValid;' in n and 'else snprintf(rpm, sizeof(rpm), "null");' in n
assert '(s.rpmValid?(s.iceOn?"true":"false"):"null")' in n
assert 'fnumIf(car.rpmValid, car.rpm, 0)' in ino
assert 'car.rpmRaw > 100U ? "ON" : "OFF"' in ino
assert 'CAN incomplet/invechit: fara comanda LIN' in a
assert 'if(autoLinPending &&\n     (vehicleSession!=SESSION_AWAKE || !car.speedValid || !car.socValid || !car.odoValid || !car.rpmValid ||' in a
assert 'expireStaleRpm(millis());\n  autoLinTick();' in ino
prefix='''#include <cassert>
#include <cstdint>
#include <cmath>
#include <algorithm>
#include "BMW_EvDistance.h"
#include "BMW_IceLinGuard.h"
struct { uint16_t rpm=0,rpmRaw=0; bool rpmValid=false; float gearboxTorqueNm=0,engineTorqueCandidateNm=0; } car;
uint32_t lastRpmOk=0,rxRpmF3=0,rxRpmA5=0,lastGearboxTorqueOk=0,lastEngineTorqueOk=0;
BmwEvDistance bmwEvDistance;
struct Frame {uint32_t identifier; uint8_t data_length_code; uint8_t data[8];};
int clampVal(int v,int lo,int hi){return std::max(lo,std::min(v,hi));}
float bmwGearboxTorqueNm(uint8_t,uint8_t){return 0;}
float bmwEngineTorqueCandidateNm(uint8_t,uint8_t){return 0;}
'''
main='''
int main(){
  Frame f3{0x0F3,8,{0xA4,0x53,0,0xC0,0xF0,0xC4,0,0xF0}};
  Frame running{0x0A5,8,{0xC5,0x12,0x64,0x28,0x86,0xB4,0x18,0x81}};
  Frame off=running; off.data[5]=off.data[6]=0;
  Frame shortA5=running; shortA5.data_length_code=6;
  BmwIceLinGuard guard; bmwEvDistance.reset(1);
  receive(f3,100); assert(!car.rpmValid && lastRpmOk==0 && rxRpmF3==1);
  receive(running,1000); assert(car.rpmValid && car.rpm==2530 && car.rpmRaw==6324 && lastRpmOk==1000);
  guard.observe(true,car.rpmValid,car.rpmRaw,1000);
  for(uint32_t t=1100;t<=1500;t+=100){receive(f3,t);expireStaleRpm(t);assert(car.rpmValid && lastRpmOk==1000 && car.rpm==2530);}
  expireStaleRpm(1501);assert(!car.rpmValid && car.rpm==2530);
  guard.observe(true,car.rpmValid,car.rpmRaw,1501);assert(!guard.waitForIce(1501));
  receive(shortA5,1600);assert(!car.rpmValid && lastRpmOk==1000);
  for(uint32_t t=1700;t<4000;t+=100){f3.data[1]=0x53+(t/100%3)*5;receive(f3,t);assert(!car.rpmValid && lastRpmOk==1000);}
  receive(off,4000);assert(car.rpmValid && car.rpm==0 && car.rpmRaw==0 && lastRpmOk==4000);
  guard.observe(true,car.rpmValid,car.rpmRaw,4000);assert(guard.waitForIce(4000));
  bmwEvDistance.observe(1000,true,car.rpmRaw); bmwEvDistance.observe(1000,true,car.rpmRaw); assert(bmwEvDistance.evUnits==1000);
  expireStaleRpm(4501);assert(!car.rpmValid && bmwEvDistance.previousIce==-1);
  bmwEvDistance.observe(1000,false,car.rpmRaw); assert(bmwEvDistance.evUnits==1000);
  receive(off,4700);bmwEvDistance.observe(1000,true,car.rpmRaw);assert(bmwEvDistance.evUnits==1000);
  bmwEvDistance.observe(1000,true,car.rpmRaw);assert(bmwEvDistance.evUnits==2000);
  receive(running,0xffffff00U);expireStaleRpm(0xf4U);assert(car.rpmValid);expireStaleRpm(0xf5U);assert(!car.rpmValid);
}
'''
with tempfile.TemporaryDirectory() as d:
    p=Path(d)/'rpm.cpp'; exe=Path(d)/'rpm'
    p.write_text(prefix+constant+'\nstatic void expireStaleRpm('+expiry+'\nvoid receive(const Frame &m, uint32_t now){switch(m.identifier){case 0x0F3:{'+f3+'case 0x0A5:{'+a5+'default: break;}}\n'+main)
    subprocess.run(['g++','-std=c++17','-I',str(root),str(p),'-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
print('PASS actual A5/F3 cases and expiration, zero vs missing, recovery, EV counter boundary, rollover, output gates')
