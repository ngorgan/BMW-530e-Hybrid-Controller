#pragma once
#include <stdint.h>
#include <stddef.h>
#include <math.h>
struct BmwGpsDateTime {
  uint16_t year=0;
  uint8_t month=0,day=0,hour=0,minute=0,second=0;
  bool gpsFixPlausible=false;
  double longitudeDeg=NAN, latitudeDeg=NAN;
};
static bool bmwDecimal2(const uint8_t* p, unsigned &out) {
  if (p[0]<'0'||p[0]>'9'||p[1]<'0'||p[1]>'9')return false;
  out=(p[0]-'0')*10+(p[1]-'0');return true;
}
static bool bmwParseGpsD0E1(const uint8_t* d,size_t len,BmwGpsDateTime &out) {
  // After the receiver version, the final 29 bytes are:
  // status(1), lon BE32, lat BE32, heading BE16, speed BE16 cm/s,
  // altitude BE16 m, DDMMYYYY ASCII(8), HHMMSS ASCII(6).
  if (!d || len<29) return false;
  const uint8_t* p=d+len-29;
  unsigned day,month,hour,minute,second,century,yy;
  if (!bmwDecimal2(p+15,day)||!bmwDecimal2(p+17,month)||
      !bmwDecimal2(p+19,century)||!bmwDecimal2(p+21,yy)||
      !bmwDecimal2(p+23,hour)||!bmwDecimal2(p+25,minute)||
      !bmwDecimal2(p+27,second)) return false;
  unsigned year=century*100+yy;
  static const unsigned mdays[]={0,31,28,31,30,31,30,31,31,30,31,30,31};
  if(year<2026||year>2035||month<1||month>12||
     hour>23||minute>59||second>59)return false;
  bool leap=year%4==0 && (year%100!=0||year%400==0);
  unsigned days=mdays[month]+(month==2&&leap?1:0);
  if (day<1||day>days)return false;
  out.year=year;out.month=month;out.day=day;
  out.hour=hour;out.minute=minute;out.second=second;
  auto be32=[](const uint8_t* x)->int32_t {
    uint32_t v=((uint32_t)x[0]<<24)|((uint32_t)x[1]<<16)|
          ((uint32_t)x[2]<<8)|x[3];return (int32_t)v;
  };
  double lon=be32(p+1)/3600000.0,lat=be32(p+5)/3600000.0;
  out.longitudeDeg=lon; out.latitudeDeg=lat;
  out.gpsFixPlausible=p[0]!=0 && isfinite(lon)&&isfinite(lat)&&
    lat>=-90&&lat<=90&&lon>=-180&&lon<=180 &&
    !(fabs(lat)<0.001&&fabs(lon)<0.001);
  return true;
}
