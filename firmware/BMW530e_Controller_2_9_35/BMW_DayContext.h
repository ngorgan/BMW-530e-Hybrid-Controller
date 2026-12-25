// Shadow 2.8.1 -- cycle-local day classification, NO vehicle control.
#pragma once
#include <stdint.h>
#include <math.h>
#include <time.h>
#include <string.h>

struct BmwCycleContext {
  int32_t key=0;
  uint8_t weekday=0; // 1=Monday ... 7=Sunday
  bool weekend=false;
  bool holiday=false;
  const char* holidayName="";
  int year=0, month=0, day=0;
};

// Gregorian Easter + Romanian Orthodox calendar (Julian Pascha converted to
// Gregorian civil date). The 13-day offset is correct for 1900..2099 only.
static int bmwDaysFromCivil(int y,unsigned m,unsigned d) {
  y -= m<=2;
  const int era=(y>=0 ? y : y-399)/400;
  const unsigned yoe=(unsigned)(y-era*400);
  const unsigned doy=(153*(int(m)+(m>2?-3:9))+2)/5 + d-1;
  const unsigned yoeDays=yoe*365+yoe/4-yoe/100+doy;
  return era*146097+(int)yoeDays-719468;
}
static void bmwCivilFromDays(int z,int& y,unsigned& m,unsigned& d) {
  z+=719468;
  const int era=(z>=0 ? z : z-146096)/146097;
  const unsigned doe=(unsigned)(z-era*146097);
  const unsigned yoe=(doe-doe/1460+doe/36524-doe/146096)/365;
  y=int(yoe)+era*400;
  const unsigned doy=doe-(365*yoe+yoe/4-yoe/100);
  const unsigned mp=(5*doy+2)/153;
  d=doy-(153*mp+2)/5+1;
  m=(unsigned)((int)mp+(mp<10?3:-9));
  y+=(m<=2);
}
static int bmwOrthodoxEasterEpochDay(int year) {
  if(year<1900||year>2099) return -1;
  int a=year%4,b=year%7,c=year%19;
  int d=(19*c+15)%30;
  int e=(2*a+4*b-d+34)%7;
  int n=d+e+114;
  // Julian month/day, then convert Julian to Gregorian via +13 days.
  const int jm=n/31, jd=n%31+1;
  // For 1900..2099 Julian civil date is Gregorian civil date + 13 days.
  return bmwDaysFromCivil(year,(unsigned)jm,(unsigned)jd)+13;
}
static BmwCycleContext bmwContextForDayKey(int32_t key) {
  BmwCycleContext r;
  if(key<18000 || key>50000) return r;
  r.key=key;
  // Unix epoch 1970-01-01 was Thursday. Monday=1.
  r.weekday=(uint8_t)(((key+3)%7+7)%7+1);
  r.weekend=(r.weekday>=6);
  unsigned mo,da;int y;
  bmwCivilFromDays(key,y,mo,da);
  r.year=y;r.month=(int)mo;r.day=(int)da;
  const int md=int(mo)*100+int(da);
  switch(md) {
    case 101:r.holidayName="Anul Nou";break;
    case 102:r.holidayName="A doua zi de Anul Nou";break;
    case 106:r.holidayName="Boboteaza";break;
    case 107:r.holidayName="Sf. Ioan";break;
    case 124:r.holidayName="Unirea Principatelor";break;
    case 501:r.holidayName="Ziua Muncii";break;
    case 601:r.holidayName="Ziua Copilului";break;
    case 815:r.holidayName="Adormirea Maicii Domnului";break;
    case 1130:r.holidayName="Sf. Andrei";break;
    case 1201:r.holidayName="Ziua Nationala";break;
    case 1225:r.holidayName="Craciun";break;
    case 1226:r.holidayName="A doua zi de Craciun";break;
  }
  const int easter=bmwOrthodoxEasterEpochDay(y);
  if(key==easter-2)r.holidayName="Vinerea Mare";
  if(key==easter)r.holidayName="Paste Ortodox";
  if(key==easter+1)r.holidayName="A doua zi de Paste";
  if(key==easter+49)r.holidayName="Rusalii";
  if(key==easter+50)r.holidayName=(md==601?"Rusalii / Ziua Copilului":"A doua zi de Rusalii");
  r.holiday=r.holidayName[0]!='\0';
  return r;
}
static float bmwCityDistanceKm(double lat,double lon,double lat0,double lon0) {
  const double k=0.017453292519943295;
  const double dlat=(lat-lat0)*k,dlon=(lon-lon0)*k;
  const double a=sin(dlat*0.5)*sin(dlat*0.5)+
       cos(lat*k)*cos(lat0*k)*sin(dlon*0.5)*sin(dlon*0.5);
  return (float)(12742.0*atan2(sqrt(a),sqrt(fmax(0.0,1.0-a))));
}
// Starting with 2.8.3 locality names come from GPS reverse geocoding.
// NO geographic restriction to Bucharest/Brasov is applied to weather.
