#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cstdarg>
#include <cmath>
#include <cstdlib>
#include <string>
#include <algorithm>
#include <map>
using std::isfinite;
template<class T,class L,class H> T constrain(T v, L lo, H hi){ return v<lo?lo:(v>hi?hi:v); }
static uint32_t nowMs=1000; static uint32_t millis(){ return nowMs; }
#define MALLOC_CAP_SPIRAM 1
#define MALLOC_CAP_8BIT 2
static void* heap_caps_calloc(size_t n,size_t s,int){ return calloc(n,s); }
struct { uint16_t motorRPM=0; float phaseAmps=0, lineAmps=0; } fd; struct { bool brake=false; } fdCfg;
#define GOV_MODE_LIMIT 0
#define GOV_MODE_HOLD 1
#define GOV_MODE_OBSERVE 2
static uint8_t govMode=GOV_MODE_LIMIT; static float govRateDps=0, lastDacV=0.6f, lastReqV=0.6f;
static bool standAutoRunning(){ return false; }
static char evts[20][300]; static int ne=0;
static void eventLog(const char* f, ...){ va_list a; va_start(a,f); vsnprintf(evts[ne%20],300,f,a); va_end(a); printf("   EVT %s\n",evts[ne%20]); ne++; }
struct Preferences { void begin(const char*,bool){} uint32_t getULong(const char*,uint32_t d){ return d; } void putULong(const char*,uint32_t){} void end(){} };
// fake SD
struct File { std::string* buf=nullptr; operator bool() const { return buf!=nullptr; } void println(const char* s){ *buf+=s; *buf+="\n"; } size_t write(const uint8_t* d,size_t n){ buf->append((const char*)d,n); return n; } void close(){} };
static std::map<std::string,std::string> files; static std::string lastName; static int opens=0;
#define FILE_WRITE 1
#define FILE_APPEND 2
struct { void mkdir(const char*){} File open(const char* p,int mode){ lastName=p; opens++; File f; f.buf=&files[p]; if(mode==FILE_WRITE) f.buf->clear(); return f; } } SD_MMC;
static void (*job)(void*)=nullptr; static bool logRunInWriter(void (*j)(void*), void*){ if(job) return false; job=j; return true; }
static float simSensor=0; static float sensorPitchNow(){ return simSensor; } static bool govAngleGyro=true;   // sensor's own angle / ang_src
#include "pop.inc"
static float pitch=0, rate=0;
static void tick(){ nowMs+=10; popSample(pitch, rate, lastReqV, lastDacV); govRateDps=rate; popTick(pitch); }
static void runWriter(){ if(job){ auto j=job; j(nullptr); job=nullptr; } }
int main(){
  int fails=0; auto check=[&](bool c,const char* m){ if(!c){ printf("  FAIL: %s\n",m); fails++; } };
  printf("P1. Normal pop: rider pins it, rolls off at 20 deg, front coasts up to ~27 deg, lands\n");
  for(int i=0;i<200;i++) tick();                                     // 2 s level
  lastReqV=3.5f; lastDacV=3.5f;
  for(int i=0;i<120;i++){ rate=fminf(rate+3,80); pitch+=rate*0.01f; if(pitch>=20){ lastReqV=0.6f; lastDacV=0.6f; } if(lastDacV<1) { rate-=8; } tick(); if(pitch>=20 && lastDacV<1) break; }
  while(rate>-60 || pitch>2){ if(lastDacV<1) rate-=4; if(rate<-60) rate=-60; pitch+=rate*0.01f; if(pitch<0){ pitch=0; rate=0; } tick(); if(pitch==0) break; }
  for(int i=0;i<100;i++) tick();
  runWriter();
  check(ne>=2 && strstr(evts[0],"POP 1") && strstr(evts[0],"power off at"),"P1 summary");
  const std::string S="/spotter/pops/session_0001.csv"; std::string& F=files[S];
  check(lastName==S, "pops go to the session file");
  check(F.find("pop,ms,pitch_deg")==0 && std::count(F.begin(),F.end(),'\n')>150,"P1 file content");
  printf("   file %s: %zu lines\n",lastName.c_str(),(size_t)std::count(F.begin(),F.end(),'\n'));
  check(F.rfind("pop,ms,pitch_deg,rate_dps,rider_v,dash_v,rpm,phase_a,line_a,brake,gov_cut,sensor_deg,ang_src\n",0)==0, "session header: pop number first, sensor_deg + ang_src");
  { size_t e=F.find('\n'), e2=F.find('\n',e+1); std::string row=F.substr(e+1,e2-e-1);
    check(row.rfind("1,0,",0)==0, "first row: pop 1, ms 0");
    check(row.size()>2 && row.compare(row.size()-2,2,",G")==0, "pop rows end with the angle source (G)"); }
  printf("P2. Long wheelie held 15 s -> recorded up to 12 s, then a new pop starts\n");
  ne=0; pitch=15; rate=0; lastReqV=lastDacV=2.0f; for(int i=0;i<1500;i++) tick(); runWriter();
  check(strstr(evts[0],"POP 2")!=nullptr,"P2 split at 12 s");
  pitch=0; for(int i=0;i<200;i++) tick(); runWriter();
  { std::string& F=files["/spotter/pops/session_0001.csv"];
    size_t hdrs=0, p=0; while((p=F.find("pop,ms",p))!=std::string::npos){ hdrs++; p++; }
    check(files.size()==1, "every pop of the session in ONE file");
    check(hdrs==1, "header written once, later pops appended");
    check(F.find("\n1,")!=std::string::npos && F.find("\n2,")!=std::string::npos && F.find("\n3,")!=std::string::npos, "pops 1, 2, 3 all in the session file");
    printf("   %zu file(s), %zu lines in the session file\n", files.size(), (size_t)std::count(F.begin(),F.end(),'\n')); }
  printf("P3. Two pops back-to-back while the SD writer is still busy -> second summary logged, file skipped (no crash)\n");
  ne=0; for(int k=0;k<2;k++){ pitch=10; for(int i=0;i<100;i++) tick(); pitch=0; for(int i=0;i<80;i++) tick(); }
  bool skipped=false; for(int i=0;i<ne;i++) if(strstr(evts[i],"not saved")) skipped=true; check(skipped,"P3 busy handled"); runWriter();
  printf("\n%s\n",fails?"SOME CHECKS FAILED":"ALL CHECKS PASSED");
}
