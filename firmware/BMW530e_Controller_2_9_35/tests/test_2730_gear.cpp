#include <cassert>
#include "../BMW_GearObserver.h"
int main(){
 for (int g=1;g<=8;++g) assert(bmwGearCandidate((uint8_t)(0x30|(g+4)))==g);
 assert(bmwGearCandidate(0x00)==-1);
 assert(bmwGearCandidate(0x04)==-1);
 assert(bmwGearCandidate(0x0d)==-1);
 assert(bmwGearCandidate(0x35)==1); // capture 21:23:25
 assert(bmwGearCandidate(0x39)==5); // capture 21:23:25
 return 0;
}
