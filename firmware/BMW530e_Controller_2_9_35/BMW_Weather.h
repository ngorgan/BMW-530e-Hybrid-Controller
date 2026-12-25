// Controller 2.9.1 -- weather for ANY valid GPS fix; locality resolved device-side.
#pragma once
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <esp_heap_caps.h>
#include <time.h>
#include "BMW_DayContext.h"

// Verified HTTPS only: selected public CA roots, without setInsecure().
static const char BMW_WEATHER_CA[] PROGMEM = R"BMWWEATHER(
-----BEGIN CERTIFICATE-----
MIIFazCCA1OgAwIBAgIRAIIQz7DSQONZRGPgu2OCiwAwDQYJKoZIhvcNAQELBQAw
TzELMAkGA1UEBhMCVVMxKTAnBgNVBAoTIEludGVybmV0IFNlY3VyaXR5IFJlc2Vh
cmNoIEdyb3VwMRUwEwYDVQQDEwxJU1JHIFJvb3QgWDEwHhcNMTUwNjA0MTEwNDM4
WhcNMzUwNjA0MTEwNDM4WjBPMQswCQYDVQQGEwJVUzEpMCcGA1UEChMgSW50ZXJu
ZXQgU2VjdXJpdHkgUmVzZWFyY2ggR3JvdXAxFTATBgNVBAMTDElTUkcgUm9vdCBY
MTCCAiIwDQYJKoZIhvcNAQEBBQADggIPADCCAgoCggIBAK3oJHP0FDfzm54rVygc
h77ct984kIxuPOZXoHj3dcKi/vVqbvYATyjb3miGbESTtrFj/RQSa78f0uoxmyF+
0TM8ukj13Xnfs7j/EvEhmkvBioZxaUpmZmyPfjxwv60pIgbz5MDmgK7iS4+3mX6U
A5/TR5d8mUgjU+g4rk8Kb4Mu0UlXjIB0ttov0DiNewNwIRt18jA8+o+u3dpjq+sW
T8KOEUt+zwvo/7V3LvSye0rgTBIlDHCNAymg4VMk7BPZ7hm/ELNKjD+Jo2FR3qyH
B5T0Y3HsLuJvW5iB4YlcNHlsdu87kGJ55tukmi8mxdAQ4Q7e2RCOFvu396j3x+UC
B5iPNgiV5+I3lg02dZ77DnKxHZu8A/lJBdiB3QW0KtZB6awBdpUKD9jf1b0SHzUv
KBds0pjBqAlkd25HN7rOrFleaJ1/ctaJxQZBKT5ZPt0m9STJEadao0xAH0ahmbWn
OlFuhjuefXKnEgV4We0+UXgVCwOPjdAvBbI+e0ocS3MFEvzG6uBQE3xDk3SzynTn
jh8BCNAw1FtxNrQHusEwMFxIt4I7mKZ9YIqioymCzLq9gwQbooMDQaHWBfEbwrbw
qHyGO0aoSCqI3Haadr8faqU9GY/rOPNk3sgrDQoo//fb4hVC1CLQJ13hef4Y53CI
rU7m2Ys6xt0nUW7/vGT1M0NPAgMBAAGjQjBAMA4GA1UdDwEB/wQEAwIBBjAPBgNV
HRMBAf8EBTADAQH/MB0GA1UdDgQWBBR5tFnme7bl5AFzgAiIyBpY9umbbjANBgkq
hkiG9w0BAQsFAAOCAgEAVR9YqbyyqFDQDLHYGmkgJykIrGF1XIpu+ILlaS/V9lZL
ubhzEFnTIZd+50xx+7LSYK05qAvqFyFWhfFQDlnrzuBZ6brJFe+GnY+EgPbk6ZGQ
3BebYhtF8GaV0nxvwuo77x/Py9auJ/GpsMiu/X1+mvoiBOv/2X/qkSsisRcOj/KK
NFtY2PwByVS5uCbMiogziUwthDyC3+6WVwW6LLv3xLfHTjuCvjHIInNzktHCgKQ5
ORAzI4JMPJ+GslWYHb4phowim57iaztXOoJwTdwJx4nLCgdNbOhdjsnvzqvHu7Ur
TkXWStAmzOVyyghqpZXjFaH3pO3JLF+l+/+sKAIuvtd7u+Nxe5AW0wdeRlN8NwdC
jNPElpzVmbUq4JUagEiuTDkHzsxHpFKVK7q4+63SM1N95R1NbdWhscdCb+ZAJzVc
oyi3B43njTOQ5yOf+1CceWxG1bQVs5ZufpsMljq4Ui0/1lvh+wjChP4kqKOJ2qxq
4RgqsahDYVvTH9w7jXbyLeiNdd8XM2w9U/t7y0Ff/9yi0GE44Za4rF2LN9d11TPA
mRGunUHBcnWEvgJBQl9nJEiU0Zsnvgc/ubhPgXRR4Xq37Z0j4r7g1SgEEzwxA57d
emyPxgcYxn/eR44/KJ4EBs+lVDR3veyJm+kXQ99b21/+jh5Xos1AnX5iItreGCc=
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIIFVzCCAz+gAwIBAgINAgPlk28xsBNJiGuiFzANBgkqhkiG9w0BAQwFADBHMQsw
CQYDVQQGEwJVUzEiMCAGA1UEChMZR29vZ2xlIFRydXN0IFNlcnZpY2VzIExMQzEU
MBIGA1UEAxMLR1RTIFJvb3QgUjEwHhcNMTYwNjIyMDAwMDAwWhcNMzYwNjIyMDAw
MDAwWjBHMQswCQYDVQQGEwJVUzEiMCAGA1UEChMZR29vZ2xlIFRydXN0IFNlcnZp
Y2VzIExMQzEUMBIGA1UEAxMLR1RTIFJvb3QgUjEwggIiMA0GCSqGSIb3DQEBAQUA
A4ICDwAwggIKAoICAQC2EQKLHuOhd5s73L+UPreVp0A8of2C+X0yBoJx9vaMf/vo
27xqLpeXo4xL+Sv2sfnOhB2x+cWX3u+58qPpvBKJXqeqUqv4IyfLpLGcY9vXmX7w
Cl7raKb0xlpHDU0QM+NOsROjyBhsS+z8CZDfnWQpJSMHobTSPS5g4M/SCYe7zUjw
TcLCeoiKu7rPWRnWr4+wB7CeMfGCwcDfLqZtbBkOtdh+JhpFAz2weaSUKK0Pfybl
qAj+lug8aJRT7oM6iCsVlgmy4HqMLnXWnOunVmSPlk9orj2XwoSPwLxAwAtcvfaH
szVsrBhQf4TgTM2S0yDpM7xSma8ytSmzJSq0SPly4cpk9+aCEI3oncKKiPo4Zor8
Y/kB+Xj9e1x3+naH+uzfsQ55lVe0vSbv1gHR6xYKu44LtcXFilWr06zqkUspzBmk
MiVOKvFlRNACzqrOSbTqn3yDsEB750Orp2yjj32JgfpMpf/VjsPOS+C12LOORc92
wO1AK/1TD7Cn1TsNsYqiA94xrcx36m97PtbfkSIS5r762DL8EGMUUXLeXdYWk70p
aDPvOmbsB4om3xPXV2V4J95eSRQAogB/mqghtqmxlbCluQ0WEdrHbEg8QOB+DVrN
VjzRlwW5y0vtOUucxD/SVRNuJLDWcfr0wbrM7Rv1/oFB2ACYPTrIrnqYNxgFlQID
AQABo0IwQDAOBgNVHQ8BAf8EBAMCAYYwDwYDVR0TAQH/BAUwAwEB/zAdBgNVHQ4E
FgQU5K8rJnEaK0gnhS9SZizv8IkTcT4wDQYJKoZIhvcNAQEMBQADggIBAJ+qQibb
C5u+/x6Wki4+omVKapi6Ist9wTrYggoGxval3sBOh2Z5ofmmWJyq+bXmYOfg6LEe
QkEzCzc9zolwFcq1JKjPa7XSQCGYzyI0zzvFIoTgxQ6KfF2I5DUkzps+GlQebtuy
h6f88/qBVRRiClmpIgUxPoLW7ttXNLwzldMXG+gnoot7TiYaelpkttGsN/H9oPM4
7HLwEXWdyzRSjeZ2axfG34arJ45JK3VmgRAhpuo+9K4l/3wV3s6MJT/KYnAK9y8J
ZgfIPxz88NtFMN9iiMG1D53Dn0reWVlHxYciNuaCp+0KueIHoI17eko8cdLiA6Ef
MgfdG+RCzgwARWGAtQsgWSl4vflVy2PFPEz0tv/bal8xa5meLMFrUKTX5hgUvYU/
Z6tGn6D/Qqc6f1zLXbBwHSs09dR2CQzreExZBfMzQsNhFRAbd03OIozUhfJFfbdT
6u9AWpQKXCBfTkBdYiJ23//OYb2MI3jSNwLgjt7RETeJ9r/tSQdirpLsQBqvFAnZ
0E6yove+7u7Y/9waLd64NnHi/Hm3lCXRSHNboTXns5lndcEZOitHTtNCjv0xyBZm
2tIMPNuzjsmhDYAPexZ3FL//2wmUspO8IFgV6dtxQ/PeEMMA3KgqlbbC1j+Qa3bb
bP6MvPJwNQzcmRk13NfIRmPVNnGuV/u3gm3c
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIIDjjCCAnagAwIBAgIQAzrx5qcRqaC7KGSxHQn65TANBgkqhkiG9w0BAQsFADBh
MQswCQYDVQQGEwJVUzEVMBMGA1UEChMMRGlnaUNlcnQgSW5jMRkwFwYDVQQLExB3
d3cuZGlnaWNlcnQuY29tMSAwHgYDVQQDExdEaWdpQ2VydCBHbG9iYWwgUm9vdCBH
MjAeFw0xMzA4MDExMjAwMDBaFw0zODAxMTUxMjAwMDBaMGExCzAJBgNVBAYTAlVT
MRUwEwYDVQQKEwxEaWdpQ2VydCBJbmMxGTAXBgNVBAsTEHd3dy5kaWdpY2VydC5j
b20xIDAeBgNVBAMTF0RpZ2lDZXJ0IEdsb2JhbCBSb290IEcyMIIBIjANBgkqhkiG
9w0BAQEFAAOCAQ8AMIIBCgKCAQEAuzfNNNx7a8myaJCtSnX/RrohCgiN9RlUyfuI
2/Ou8jqJkTx65qsGGmvPrC3oXgkkRLpimn7Wo6h+4FR1IAWsULecYxpsMNzaHxmx
1x7e/dfgy5SDN67sH0NO3Xss0r0upS/kqbitOtSZpLYl6ZtrAGCSYP9PIUkY92eQ
q2EGnI/yuum06ZIya7XzV+hdG82MHauVBJVJ8zUtluNJbd134/tJS7SsVQepj5Wz
tCO7TG1F8PapspUwtP1MVYwnSlcUfIKdzXOS0xZKBgyMUNGPHgm+F6HmIcr9g+UQ
vIOlCsRnKPZzFBQ9RnbDhxSJITRNrw9FDKZJobq7nMWxM4MphQIDAQABo0IwQDAP
BgNVHRMBAf8EBTADAQH/MA4GA1UdDwEB/wQEAwIBhjAdBgNVHQ4EFgQUTiJUIBiV
5uNu5g/6+rkS7QYXjzkwDQYJKoZIhvcNAQELBQADggEBAGBnKJRvDkhj6zHd6mcY
1Yl9PMWLSn/pvtsrF9+wX3N3KjITOYFnQoQj8kVnNeyIv/iPsGEMNKSuIEyExtv4
NeF22d+mQrvHRAiGfzZ0JFrabA0UWTW98kndth/Jsw1HKj2ZL7tcu7XUIOGZX1NG
Fdtom/DzMNU+MeKNhJ7jitralj41E6Vf8PlwUHBHQRFXGU7Aj64GxJUTFy8bJZ91
8rGOmaFvE7FBcf6IKshPECBV1/MUReXgRPTqh5Uykw7+U0b6LJ3/iyK5S9kJRaTe
pLiaWN0bfVKfjllDiIGknibVb63dDcY3fe0Dkhvld1927jyNxF1WW6LZZm6zNTfl
MrY=
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIIDQTCCAimgAwIBAgITBmyfz5m/jAo54vB4ikPmljZbyjANBgkqhkiG9w0BAQsF
ADA5MQswCQYDVQQGEwJVUzEPMA0GA1UEChMGQW1hem9uMRkwFwYDVQQDExBBbWF6
b24gUm9vdCBDQSAxMB4XDTE1MDUyNjAwMDAwMFoXDTM4MDExNzAwMDAwMFowOTEL
MAkGA1UEBhMCVVMxDzANBgNVBAoTBkFtYXpvbjEZMBcGA1UEAxMQQW1hem9uIFJv
b3QgQ0EgMTCCASIwDQYJKoZIhvcNAQEBBQADggEPADCCAQoCggEBALJ4gHHKeNXj
ca9HgFB0fW7Y14h29Jlo91ghYPl0hAEvrAIthtOgQ3pOsqTQNroBvo3bSMgHFzZM
9O6II8c+6zf1tRn4SWiw3te5djgdYZ6k/oI2peVKVuRF4fn9tBb6dNqcmzU5L/qw
IFAGbHrQgLKm+a/sRxmPUDgH3KKHOVj4utWp+UhnMJbulHheb4mjUcAwhmahRWa6
VOujw5H5SNz/0egwLX0tdHA114gk957EWW67c4cX8jJGKLhD+rcdqsq08p8kDi1L
93FcXmn/6pUCyziKrlA4b9v7LWIbxcceVOF34GfID5yHI9Y/QCB/IIDEgEw+OyQm
jgSubJrIqg0CAwEAAaNCMEAwDwYDVR0TAQH/BAUwAwEB/zAOBgNVHQ8BAf8EBAMC
AYYwHQYDVR0OBBYEFIQYzIU07LwMlJQuCFmcx7IQTgoIMA0GCSqGSIb3DQEBCwUA
A4IBAQCY8jdaQZChGsV2USggNiMOruYou6r4lK5IpDB/G/wkjUu0yKGX9rbxenDI
U5PMCCjjmCXPI6T53iHTfIUJrU6adTrCC2qJeHZERxhlbI1Bjjt/msv0tadQ1wUs
N+gDS63pYaACbvXy8MWy7Vu33PqUXHeeE6V/Uq2V8viTO96LXFvKWlJbYK8U90vv
o/ufQJVtMVT8QtPHRh8jrdkPSHCa2XV4cdFyQzR1bldZwgJcJmApzyMZFo6IQ6XU
5MsI+yMRQ+hDKXJioaldXgjUkK642M4UwtBV8ob2xJNDd2ZhwLnoQdeXeGADbkpy
rqXRfboQnoZsG4q5WTP468SQvvG5
-----END CERTIFICATE-----
)BMWWEATHER";

struct BmwWeatherReading {
  bool valid = false;
  uint32_t seq=0, observedUnix=0, lastOkUptimeMs=0;
  double lat=0.0, lon=0.0;
  char urbanZone[72] = "UNKNOWN"; // actual locality, never a two-city whitelist
  float temperatureC=NAN,precipitation15mMm=NAN,rain15mMm=NAN;
  float snowfall15mCm=NAN,cloudCoverPct=NAN,windSpeedKmh=NAN;
  int16_t weatherCode=-1;
};
static BmwWeatherReading bmwWeatherLatest;
static uint32_t bmwWeatherLastAttemptMs=0;
static bool bmwWeatherAttempted=false;
static uint32_t bmwWeatherFailureCount=0;
static uint32_t bmwWeatherAttemptCount=0;
static int bmwWeatherHttpCode=0;
static const char* bmwWeatherState="waiting_gps";
static bool bmwWeatherLastAttemptOk=false;
static double bmwWeatherAttemptLat=0, bmwWeatherAttemptLon=0;

static uint32_t bmwGeocodeFailureCount=0;
static uint32_t bmwGeocodeLastTryMs=0;
static bool bmwGeocodeAttempted=false;
static bool bmwGeocodeCacheValid=false;
static char bmwGeocodeCacheName[72] = "";
static double bmwGeocodeCacheLat=0.0, bmwGeocodeCacheLon=0.0;

// Diagnostics kept in the existing network task; never called from LIN ISR.
struct BmwHttpsDiag {
  int dns=0, http=0, tls=0;
  uint32_t heap=0, largest=0, heapAfter=0, largestAfter=0, epoch=0, dnsMs=0, getMs=0, stack=0;
  char ip[16]="";
  char tlsText[128]="";
};
static BmwHttpsDiag bmwWxDiag, bmwGeoDiag;
static bool bmwHttpsPrepare(BmwHttpsDiag& d,const char* host) {
  d=BmwHttpsDiag{};
  d.heap=ESP.getFreeHeap();
  d.largest=heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT);
  d.epoch=(uint32_t)time(nullptr);
  d.stack=(uint32_t)uxTaskGetStackHighWaterMark(nullptr);
  IPAddress ip;
  uint32_t start=millis();
  d.dns=WiFi.hostByName(host,ip);
  d.dnsMs=millis()-start;
  if(d.dns==1) snprintf(d.ip,sizeof(d.ip),"%s",ip.toString().c_str());
  return d.dns==1;
}
static void bmwHttpsResult(BmwHttpsDiag& d,WiFiClientSecure& client,int code,uint32_t start) {
  d.http=code; d.getMs=millis()-start;
  if(code<0) d.tls=client.lastError(d.tlsText,sizeof(d.tlsText));
  for(char* c=d.tlsText;*c;++c) if((unsigned char)*c<32 || *c=='"' || *c=='\\') *c=' ';
  d.heapAfter=ESP.getFreeHeap();
  d.largestAfter=heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT);
}

static constexpr uint32_t BMW_WEATHER_INTERVAL_MS=15UL*60UL*1000UL;
static constexpr uint32_t BMW_WEATHER_RETRY_MS=60UL*1000UL;

static bool bmwWeatherJsonNumber(const String& body,const char* key,double& out) {
  const String pattern=String("\"")+String(key)+"\":";
  int i=body.indexOf(pattern);
  if(i<0) return false;
  i+=(int)pattern.length();
  while(i<(int)body.length() && (body[(unsigned)i]==' '||body[(unsigned)i]=='\t'))++i;
  if(i>=(int)body.length() || body.startsWith("null",i)) return false;
  const char* p=body.c_str()+i;
  char* end=nullptr;
  const double v=strtod(p,&end);
  if(!end || end==p || !isfinite(v))return false;
  if(*end!=',' && *end!='}' && *end!=' ' && *end!='\n')return false;
  out=v;
  return true;
}
static bool bmwWeatherParse(const String& json,BmwWeatherReading& r) {
  int a=json.indexOf("\"current\"");
  if(a<0)return false;
  a=json.indexOf(':',a);
  if(a<0)return false;
  a=json.indexOf('{',a+1);
  const int b=json.indexOf('}',a+1);
  if(b<=a || (b-a)>1500)return false;
  const String obj=json.substring(a,b+1);
  double stamp,code,temp,precip,rain,snow,cloud,wind;
  if(!bmwWeatherJsonNumber(obj,"time",stamp) || stamp<1730000000.0 || stamp>4102444800.0 ||
     !bmwWeatherJsonNumber(obj,"temperature_2m",temp) || temp< -60 || temp>65 ||
     !bmwWeatherJsonNumber(obj,"weather_code",code) || code<0 || code>99 ||
     !bmwWeatherJsonNumber(obj,"precipitation",precip) || precip<0 || precip>100 ||
     !bmwWeatherJsonNumber(obj,"rain",rain) || rain<0 || rain>100 ||
     !bmwWeatherJsonNumber(obj,"snowfall",snow) || snow<0 || snow>100 ||
     !bmwWeatherJsonNumber(obj,"cloud_cover",cloud) || cloud<0 || cloud>100 ||
     !bmwWeatherJsonNumber(obj,"wind_speed_10m",wind) || wind<0 || wind>220)return false;
  r.observedUnix=(uint32_t)stamp;
  r.temperatureC=(float)temp;
  r.weatherCode=(int16_t)code;
  r.precipitation15mMm=(float)precip;
  r.rain15mMm=(float)rain;
  r.snowfall15mCm=(float)snow;
  r.cloudCoverPct=(float)cloud;
  r.windSpeedKmh=(float)wind;
  r.valid=true;
  return true;
}
static bool bmwWeatherQuery(double lat,double lon,BmwWeatherReading& output) {
  if(!bmwHttpsPrepare(bmwWxDiag,"api.open-meteo.com")) {
    bmwWeatherHttpCode=0; bmwWeatherState="dns_failed"; return false;
  }
  WiFiClientSecure client;
  client.setCACert(BMW_WEATHER_CA);
  client.setTimeout(5000);
  HTTPClient http;
  http.setConnectTimeout(5000);
  http.setTimeout(6000);
  char url[430];
  snprintf(url,sizeof(url),
    "https://api.open-meteo.com/v1/forecast?latitude=%.5f&longitude=%.5f"
    "&current=temperature_2m,weather_code,precipitation,rain,snowfall,cloud_cover,wind_speed_10m"
    "&timeformat=unixtime&timezone=GMT&forecast_days=1",lat,lon);
  bmwWeatherHttpCode=0;
  if(!http.begin(client,url)){bmwWeatherState="http_begin_failed";bmwWxDiag.http=-1000;return false;}
  http.addHeader("Accept","application/json");
  http.addHeader("User-Agent","BMW530e-Controller/2.9.1 (weather every 15 min)");
  const uint32_t getStart=millis();
  const int code=http.GET();
  bmwHttpsResult(bmwWxDiag,client,code,getStart);
  bmwWeatherHttpCode=code;
  bmwWeatherState=code==200?"parse_failed":(code<0?"transport_failed":"http_error");
  bool ok=false;
  if(code==200) {
    const int size=http.getSize();
    if(size<0 || size<=4096) {
      const String body=http.getString();
      if(body.length()>0 && body.length()<4096)ok=bmwWeatherParse(body,output);
    }
  }
  http.end(); client.stop();
  return ok;
}
// City-level reverse geocoding runs on the ESP32 only, after the weather GET.
// This provider's free /reverse-geocode-client is for direct GPS device calls
// (not for offline bulk geocoding). Cache geocode names per ~1 km area so it
// is not requested every time the forecast is refreshed.
static bool bmwGeoString(const String& body,const char* key,char* out,size_t cap) {
  if(cap<2)return false;
  out[0]='\0';
  const String pattern=String("\"")+String(key)+"\":";
  const int at=body.indexOf(pattern);
  if(at<0)return false;
  int i=at+(int)pattern.length();
  while(i<(int)body.length() && body[(unsigned)i]==' ')++i;
  if(i>=(int)body.length() || body[(unsigned)i]!='"')return false;
  ++i;
  size_t n=0;
  for(;i<(int)body.length() && n+4<cap;++i) {
    uint8_t c=(uint8_t)body[(unsigned)i];
    if(c=='"')break;
    if(c=='\\') {
      if(++i>=(int)body.length())break;
      c=(uint8_t)body[(unsigned)i];
      // Provider normally sends UTF-8. Decode common JSON unicode escapes
      // to avoid mangling Romanian diacritics if sent as \uXXXX.
      if(c=='u' && i+4<(int)body.length()) {
        uint32_t cp=0;bool ok=true;
        for(int j=1;j<=4;++j) {
          const char h=body[(unsigned)(i+j)];
          cp<<=4;
          if(h>='0'&&h<='9')cp+=(uint32_t)(h-'0');
          else if(h>='a'&&h<='f')cp+=(uint32_t)(h-'a'+10);
          else if(h>='A'&&h<='F')cp+=(uint32_t)(h-'A'+10);
          else ok=false;
        }
        if(ok && cp>=32 && cp!=34 && cp!=92 && !(cp>=0xD800&&cp<=0xDFFF)) {
          if(cp<0x80)out[n++]=(char)cp;
          else if(cp<0x800){out[n++]=(char)(0xC0|(cp>>6));out[n++]=(char)(0x80|(cp&63));}
          else {out[n++]=(char)(0xE0|(cp>>12));out[n++]=(char)(0x80|((cp>>6)&63));out[n++]=(char)(0x80|(cp&63));}
        }
        i+=4;continue;
      }
      if(c=='n'||c=='r'||c=='t')c=' ';
    }
    if(c<32 || c=='"' || c=='\\')c=' '; // JSON-safe label
    out[n++]=(char)c;
  }
  out[n]='\0';
  return n>0;
}
static bool bmwGeoLookup(double lat,double lon,char* locality,size_t len) {
  if(len<2)return false;
  locality[0]='\0';
  if(!bmwHttpsPrepare(bmwGeoDiag,"api.bigdatacloud.net"))return false;
  WiFiClientSecure client;
  client.setCACert(BMW_WEATHER_CA); // GTS, ISRG, DigiCert, Amazon roots
  client.setTimeout(5000);
  HTTPClient http;
  http.setConnectTimeout(5000);
  http.setTimeout(6000);
  char url[250];
  snprintf(url,sizeof(url),
    "https://api.bigdatacloud.net/data/reverse-geocode-client?latitude=%.5f&longitude=%.5f&localityLanguage=ro",
    lat,lon);
  if(!http.begin(client,url)){bmwGeoDiag.http=-1000;return false;}
  http.addHeader("Accept","application/json");
  http.addHeader("User-Agent","BMW530e-Controller/2.9.1 (GPS device reverse geocoding)");
  const uint32_t getStart=millis();
  const int code=http.GET();
  bmwHttpsResult(bmwGeoDiag,client,code,getStart);
  bool ok=false;
  if(code==200) {
    const int size=http.getSize();
    if(size<0 || size<=12288) {
      const String json=http.getString();
      if(json.length()>0 && json.length()<=12288) {
        // city is preferred over suburb/locality so Bucharest sectors don't
        // end up as separate statistical cities.
        ok=bmwGeoString(json,"city",locality,len);
        if(!ok)ok=bmwGeoString(json,"locality",locality,len);
        if(!ok)ok=bmwGeoString(json,"principalSubdivision",locality,len);
      }
    }
  }
  http.end();client.stop();
  return ok;
}
static void bmwGeoResolve(double lat,double lon,uint32_t nowMs,char* dest,size_t size) {
  if(size==0)return;
  strncpy(dest,"UNKNOWN",size-1);dest[size-1]='\0';
  const bool near=bmwGeocodeCacheValid &&
      bmwCityDistanceKm(lat,lon,bmwGeocodeCacheLat,bmwGeocodeCacheLon)<1.0f;
  if(near) {
    strncpy(dest,bmwGeocodeCacheName,size-1);dest[size-1]='\0';return;
  }
  if(bmwGeocodeAttempted && (uint32_t)(nowMs-bmwGeocodeLastTryMs)<60000UL)return;
  bmwGeocodeAttempted=true;bmwGeocodeLastTryMs=nowMs;
  char found[72];
  if(bmwGeoLookup(lat,lon,found,sizeof(found))) {
    strncpy(dest,found,size-1);dest[size-1]='\0';
    strncpy(bmwGeocodeCacheName,found,sizeof(bmwGeocodeCacheName)-1);
    bmwGeocodeCacheName[sizeof(bmwGeocodeCacheName)-1]='\0';
    bmwGeocodeCacheLat=lat;bmwGeocodeCacheLon=lon;bmwGeocodeCacheValid=true;
    Serial.printf("GEOCODE: %s (%0.5f,%0.5f)\n",dest,lat,lon);
  } else {
    ++bmwGeocodeFailureCount;
    Serial.printf("GEOCODE: fail #%lu at %0.5f,%0.5f\n",
        (unsigned long)bmwGeocodeFailureCount,lat,lon);
  }
}

static bool bmwWeatherMaybeFetch(double lat,double lon,const char* zone,
                                  uint32_t gpsCapturedAtS,uint32_t nowMs,
                                  uint32_t gpsMaxAgeS=1200UL) {
  (void)zone; // no geographic whitelist
  if(!isfinite(lat)||!isfinite(lon)||fabs(lat)>90.0||fabs(lon)>180.0 ||
     (lat==0.0 && lon==0.0) || !gpsCapturedAtS ||
     (nowMs/1000UL)<gpsCapturedAtS ||
     (uint32_t)(nowMs/1000UL-gpsCapturedAtS)>gpsMaxAgeS){bmwWeatherState="gps_invalid_or_old";return false;}
  if(WiFi.status()!=WL_CONNECTED || time(nullptr)<1730000000){bmwWeatherState="waiting_network_or_clock";return false;}
  const uint32_t interval=bmwWeatherLastAttemptOk?BMW_WEATHER_INTERVAL_MS:BMW_WEATHER_RETRY_MS;
  const bool moved=bmwWeatherAttempted && bmwCityDistanceKm(lat,lon,bmwWeatherAttemptLat,bmwWeatherAttemptLon)>=1.0f;
  const uint32_t elapsed=nowMs-bmwWeatherLastAttemptMs;
  if(bmwWeatherAttempted && elapsed<interval && !(moved && elapsed>=BMW_WEATHER_RETRY_MS))return false;
  bmwWeatherAttempted=true;
  bmwWeatherLastAttemptMs=nowMs;
  bmwWeatherAttemptLat=lat;bmwWeatherAttemptLon=lon;
  ++bmwWeatherAttemptCount;
  bmwWeatherLastAttemptOk=false;
  bmwWeatherState="querying";
  // Locality lookup is independent: we keep the city even if weather fails.
  char locality[72];
  bmwGeoResolve(lat,lon,nowMs,locality,sizeof(locality));
  BmwWeatherReading next;
  if(!bmwWeatherQuery(lat,lon,next)) {
    ++bmwWeatherFailureCount;
    Serial.printf("WEATHER: %s HTTP=%d failure #%lu\n",bmwWeatherState,bmwWeatherHttpCode,(unsigned long)bmwWeatherFailureCount);
    return false;
  }
  next.seq=bmwWeatherLatest.seq+1;
  next.lat=lat;next.lon=lon;
  // Geocoding failure must NOT discard the weather observation.
  strncpy(next.urbanZone,locality,sizeof(next.urbanZone)-1);
  next.urbanZone[sizeof(next.urbanZone)-1]='\0';
  next.lastOkUptimeMs=millis();
  bmwWeatherLatest=next;
  bmwWeatherLastAttemptOk=true;
  bmwWeatherState="ok";
  Serial.printf("WEATHER: %s code=%d temp=%.1f precip=%.2fmm/15min seq=%lu\n",
    next.urbanZone,(int)next.weatherCode,(double)next.temperatureC,
    (double)next.precipitation15mMm,(unsigned long)next.seq);
  return true;
}
