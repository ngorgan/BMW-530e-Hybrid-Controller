#include <cassert>
#include <cstring>
#include <cstdio>
#include "../BMW_LinTiming.h"
int main(){
 using T=BmwLinTiming; T t;
 const uint32_t edges[]={0,4999,5000,9999,10000,19999,20000,49999,50000,99999,100000,UINT32_MAX};
 for(unsigned i=0;i<12;++i)assert(T::bin(edges[i])==i/2);
 t.tick(1000,T::BOOT,0);
 t.capture(6000,5650,0,1000);t.decoded(true);t.endDecode();
 t.tick(5000,0,0);assert(t.group==T::GROUP_TRANSIENT);
 t.tick(6000,0,0);assert(t.group==T::GROUP_NORMAL);
 t.capture(5651,5650,350,6000);t.decoded(true);t.endDecode();
 auto g=t.begin(7000,0,0);t.finish(T::OP_GPS,g,90000,8);
 t.tick(92000,0,8);assert(t.group==T::GROUP_GPS && t.tickGap==86000);
 t.capture(68000,5650,24000,92000);t.decoded(false);t.cancel(1,5,92100,0);t.endDecode();
 assert(t.end[3]==1 && t.end[4]==68000 && t.end[5]==62350 && t.end[8]==1);
 assert(t.buckets[T::GROUP_GPS].bad==1 && t.buckets[T::GROUP_GPS].overwritten==8);
 assert(t.ops[T::OP_GPS].lastLost==8 && t.ops[T::OP_GPS].lastDuration==83000);
 t.cancel(2,22,93000,0);assert(!t.end[3] && t.end[10]==1000);
 auto n=t.begin(94000,8,0);t.finish(T::OP_NVS,n,104000,9);
 t.tick(105000,0,9);assert(t.group==T::GROUP_NVS);
 t.capture(20000,5650,85000,105000);t.decoded(true);t.endDecode();
 assert(t.peak[0]==68000 && t.peak[3]==T::GROUP_GPS);
 uint32_t a[T::WORDS]={};t.snapshot(a);static_assert(T::WORDS==100,"schema");
 assert(a[0]==20000 && a[1]==14350 && a[4]==T::GROUP_NVS && a[8]==86000);
 assert(a[16]==1 && a[17]==0 && a[16+2*9+1]==1 && a[16+2*9+2]==8);
 assert(a[61]==1 && a[63]==83000 && a[65]==8 && a[82]==2 && a[94]==68000);
 t.clearPeak();assert(t.peak[0]==0 && t.buckets[T::GROUP_GPS].bad==1);
 auto g2=t.begin(106000,9,0);t.finish(T::OP_GPS,g2,110000,9);
 auto n2=t.begin(111000,9,0);t.finish(T::OP_ARCHIVE,n2,112000,10);
 t.tick(113000,0,10);assert(t.group==T::GROUP_MIXED && t.buckets[T::GROUP_MIXED].overwritten==1);
 T wrap;wrap.tick(UINT32_MAX-100,0,UINT32_MAX);wrap.tick(100,0,0);assert(wrap.tickGap==201 && wrap.buckets[T::GROUP_NORMAL].overwritten==0);
 auto w=wrap.begin(UINT32_MAX-50,UINT32_MAX,0);wrap.finish(T::OP_GPS,w,50,1);assert(wrap.ops[0].lastDuration==101 && wrap.ops[0].lastLost==2);
 // Serialization all 32-bit maxima; exact-fit and one-byte-too-short must preserve original.
 for(auto &v:a)v=UINT32_MAX;
 char buf[1200]="{\"x\":1}";auto len=strlen(buf);
 assert(T::appendJson(buf,sizeof(buf),len,a));auto needed=strlen(buf)+1;
 assert(strstr(buf,"\"lin_timing_v1\":[4294967295,4294967295") && buf[needed-3]==']' && buf[needed-2]=='}');
 strcpy(buf,"{\"x\":1}");assert(!T::appendJson(buf,needed-1,len,a));assert(!strcmp(buf,"{\"x\":1}"));
 assert(T::appendJson(buf,needed,len,a));assert(strlen(buf)+1==needed);
 puts(buf);
}
