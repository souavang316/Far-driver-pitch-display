// Ground-test simulator: bike + rider on the road, laggy torque-mode controller, 4-5 Hz rpm frames.
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cstdarg>
#include <cmath>
#include <string>
#include <random>
static uint32_t nowMs=1000; static uint32_t millis(){ return nowMs; }
#define HIGH 1
#define LOW 0
#define OUTPUT 1
static void digitalWrite(int,int){} static void pinMode(int,int){}
struct String { std::string v; String(float f,int d){ char b[32]; snprintf(b,32,"%.*f",d,f); v=b; } const char* c_str() const { return v.c_str(); } };
struct { bool commsActive=true; uint16_t motorRPM=0; float lineAmps=0, batteryVoltage=77, vehicleSpeed=0; unsigned long lastPacketTime=0; } fd;
struct { bool brake=false; } fdCfg;
static uint16_t fdMem[256]; static uint32_t fdMemMs[256]; static bool fdMemHas(uint8_t){ return true; }
static bool quiet=true; static char lastEvt[300]="";
static void eventLog(const char* f, ...){ va_list a; va_start(a,f); vsnprintf(lastEvt,sizeof(lastEvt),f,a); va_end(a); if(!quiet) printf("     [%7.2fs] %s\n",nowMs/1000.0,lastEvt); }
static void testLog(const char*,const char*){}
static void toast(const char*){}
static void logStart(bool){}
#define STAND_HANDS_OFF 0.10f
volatile uint8_t standTestPct=0; volatile uint32_t standTestStartMs=0; volatile bool standCut=true; volatile bool standGroundRun=false; volatile float standGripPos=0; volatile bool guardLatch=false; volatile bool relayOn=true; volatile float standDrivePct=0; volatile uint32_t standBeatMs=0;
struct StandPreset { uint8_t pct; uint16_t standRpm; uint8_t gndMph; };
static const StandPreset STAND_PRESETS[] = { { 20, 2000, 7 }, { 20, 3000, 9 }, { 25, 4000, 11 } };
#define GND_MIN_TARGET_RPM 300
#define GND_MAX_TARGET_RPM 3000
static float fdMphPerRpm() { return 0.0062f; }   // real bike: 2.50-10 tire, 65/9 sprockets
#define GND_MAX_PCT 35
#define GND_RAMP_SLOW 2.5f
static uint8_t standPresetIdx = 1;
#define standSelPct (STAND_PRESETS[standPresetIdx].pct)
#include "auto.inc"
// ---- plant ----
struct Plant { float start, gain, lag, drag0, drag1, regen, brakeDec; } P;
static float rpmF=0, eff=0, prevCmd=0; static bool regenOn=false, brakeHeld=false, e2Stop=false; static uint32_t lastE2=0;
static float maxDrive=0, maxRpm=0;
static void step(){
  nowMs+=10; standBeatMs=standBeatMs; 
  float cmd = (standTestPct && !standCut) ? fminf(fmaxf(standDrivePct,0.f),(float)standTestPct) : -1.f;   // -1 = idle 0.60 V
  if (cmd>maxDrive) maxDrive=cmd;
  if (cmd<0 && prevCmd>0.5f*P.start) regenOn=true;          // snap below throttle-low from a pushing level -> release regen
  if (cmd>=P.start) regenOn=false;
  prevCmd=cmd;
  float tq = brakeHeld ? 0.f : fmaxf(cmd-P.start,0.f);
  eff += (tq-eff)*(10.f/P.lag);
  float acc = eff*P.gain - (rpmF>0 ? P.drag0+P.drag1*rpmF : 0) - (regenOn&&rpmF>50 ? P.regen:0) - (brakeHeld&&rpmF>0 ? P.brakeDec:0);
  rpmF += acc*0.01f; if(rpmF<0) rpmF=0; if(rpmF>maxRpm) maxRpm=rpmF;
  fd.lineAmps = regenOn&&rpmF>50 ? -1.0f : eff*0.5f;
  fd.lastPacketTime=nowMs;
  if (!e2Stop && nowMs-lastE2>=220){ lastE2=nowMs; fdMemMs[0xE2]=nowMs; fd.motorRPM=(uint16_t)rpmF; fd.vehicleSpeed=rpmF*0.0062f; fdCfg.brake=brakeHeld; }
  standAutoTick();
}
static int fails=0; static void check(bool c,const char* m){ if(!c){ printf("  FAIL: %s  (last event: %s)\n",m,lastEvt); fails++; } }
static void reset(std::mt19937& rng){ std::uniform_real_distribution<float> U(0,1);
  P.start=2+4*U(rng); P.gain=30+90*U(rng); P.lag=100+150*U(rng); P.drag0=20+30*U(rng); P.drag1=0.03f+0.05f*U(rng); P.regen=120+120*U(rng); P.brakeDec=600;
  rpmF=0; eff=0; prevCmd=-1; regenOn=false; brakeHeld=false; e2Stop=false; maxDrive=0; maxRpm=0; fd.commsActive=true; relayOn=true; standGripPos=0; }
int main(){
  std::mt19937 rng(11); float tgt=standSelGndRpmGet();
  printf("G1. GND REGEN, 200 random bikes/controllers (start 2-6%%, push 30-120 rpm/s per %%, lag 0.1-0.25 s)\n");
  { int notDone=0, overs=0, capViol=0; float worstOver=0, longest=0;
    for(int k=0;k<200;k++){ reset(rng); standAutoStart(1); uint32_t t0=nowMs; while(standAutoRunning() && nowMs-t0<80000) step();
      if(standAutoRunning()){ notDone++; standAutoStop("t"); }
      float ov=maxRpm/tgt; if(ov>worstOver) worstOver=ov; if(ov>1.6f) overs++; if(maxDrive>35.01f) capViol++;
      float t=(nowMs-t0)/1000.f; if(t>longest) longest=t; for(int i=0;i<300;i++) step(); }
    printf("   unfinished %d, top speed reached max %.2fx target, over 1.6x: %d, throttle over 35%%: %d, longest run %.1f s\n",notDone,worstOver,overs,capViol,longest);
    check(notDone==0 && overs==0 && capViol==0,"G1 regen runs"); }
  printf("G2. GND EASE, 200 random: speed must stay under 1.4x target while easing off\n");
  { int overs=0; float worst=0;
    for(int k=0;k<200;k++){ reset(rng); standAutoStart(2); uint32_t t0=nowMs; while(standAutoRunning() && nowMs-t0<80000) step(); if(standAutoRunning()) standAutoStop("t");
      float ov=maxRpm/tgt; if(ov>worst) worst=ov; if(ov>1.45f) overs++; for(int i=0;i<300;i++) step(); }
    printf("   worst top speed %.2fx target, over 1.45x: %d\n",worst,overs); check(overs==0,"G2 ease overshoot"); }
  quiet=true;
  printf("G3. Brake squeezed mid-spin, then released: test must end, throttle must NOT come back\n");
  { reset(rng); standAutoStart(1); while(auState!=AU_SPIN) step(); for(int i=0;i<150;i++) step(); brakeHeld=true; for(int i=0;i<40;i++) step();
    bool ended=!standAutoRunning(); brakeHeld=false; float mx=0; for(int i=0;i<500;i++){ step(); float c=(standTestPct&&!standCut)?standDrivePct:0; if(c>mx) mx=c; }
    printf("   test running %d, max test throttle after release %.1f%% (%s)\n",!ended,mx,lastEvt); check(ended && mx==0,"G3 brake"); }
  printf("G4. Controller link lost mid-spin -> soft ease-out (no snap, no regen jolt), test ends within ~1.6 s\n");
  { reset(rng); standAutoStart(1); while(auState!=AU_SPIN) step(); for(int i=0;i<150;i++) step(); float before=standDrivePct; fd.commsActive=false;
    uint32_t t=nowMs; float prev=1e9; bool rose=false; while(standAutoRunning() && nowMs-t<4000){ step(); float c=(standTestPct&&!standCut)?standDrivePct:0; if(c>prev+0.001f) rose=true; prev=c; }
    printf("   ended after %.2f s, throttle rose: %d, regen jolt: %d (%s)\n",(nowMs-t)/1000.0,rose,regenOn,lastEvt); check(!standAutoRunning() && !rose && !regenOn && nowMs-t<=1700,"G4 link soft stop"); fd.commsActive=true; (void)before; }
  printf("G5. rpm frames stop (other frames still flowing) mid-spin -> soft stop, ends within ~2.3 s\n");
  { reset(rng); standAutoStart(1); while(auState!=AU_SPIN) step(); for(int i=0;i<150;i++) step(); e2Stop=true; uint32_t t=nowMs; while(standAutoRunning() && nowMs-t<5000) step();
    printf("   ended after %.2f s, regen jolt %d (%s)\n",(nowMs-t)/1000.0,regenOn,lastEvt); check(!standAutoRunning() && !regenOn && nowMs-t<=2400,"G5 stale"); e2Stop=false; }
  printf("G5b. Link lost, then brake squeezed during the soft ease-out -> immediate stop\n");
  { reset(rng); standAutoStart(1); while(auState!=AU_SPIN) step(); for(int i=0;i<150;i++) step(); fd.commsActive=false; step(); step(); brakeHeld=true; fdCfg.brake=true; step();
    check(!standAutoRunning(),"G5b brake during soft stop"); brakeHeld=false; fdCfg.brake=false; fd.commsActive=true; }
  printf("G6. Rider twists the throttle mid-spin -> stop\n");
  { reset(rng); standAutoStart(1); while(auState!=AU_SPIN) step(); for(int i=0;i<150;i++) step(); standGripPos=0.3f; step();
    check(!standAutoRunning(),"G6 twist"); standGripPos=0; }
  printf("G7. Bike still rolling at the start -> no spin, gives up after 15 s\n");
  { reset(rng); rpmF=150; P.drag0=0; P.drag1=0; standAutoStart(1); uint32_t t=nowMs; bool spun=false; while(standAutoRunning() && nowMs-t<20000){ step(); if(auState==AU_SPIN) spun=true; }
    printf("   spun %d, gave up after %.1f s (%s)\n",spun,(nowMs-t)/1000.0,lastEvt); check(!spun && !standAutoRunning(),"G7 rolling"); }
  printf("G8. Brake held at the start -> no spin\n");
  { reset(rng); brakeHeld=true; standAutoStart(1); bool spun=false; uint32_t t=nowMs; while(standAutoRunning() && nowMs-t<20000){ step(); if(auState==AU_SPIN) spun=true; }
    printf("   spun %d (%s)\n",spun,lastEvt); check(!spun,"G8 brake at start"); brakeHeld=false; }
  printf("G9. Target unreachable (very weak push / uphill) -> cut at 14 s, throttle never over 35%%\n");
  { reset(rng); P.gain=3; standAutoStart(1); uint32_t t=nowMs; uint32_t cutAt=0; while(standAutoRunning() && nowMs-t<70000){ step(); if(!cutAt && auState==AU_STOP) cutAt=nowMs; }
    printf("   cut after %.1f s of spin, max throttle %.1f%% (%s)\n",(cutAt-t)/1000.0-2.0,maxDrive,auCutWhy); check(maxDrive<=35.01f && cutAt && (cutAt-t)<=16200,"G9 unreachable"); }
  printf("G10. Relay drops mid-spin -> stop\n");
  { reset(rng); standAutoStart(1); while(auState!=AU_SPIN) step(); for(int i=0;i<100;i++) step(); relayOn=false; step(); check(!standAutoRunning(),"G10 relay"); relayOn=true; }
  printf("G11. STAND x8 with a wheel in the air (fast, light): all 8 runs complete, no stray throttle between runs\n");
  { reset(rng); P.gain=900; P.drag0=300; P.drag1=0.15f; P.regen=900; P.lag=100; standAutoStart(0); uint32_t t=nowMs; int stray=0;
    while(standAutoRunning() && nowMs-t<700000){ step(); bool drv=standTestPct&&!standCut&&standDrivePct>0; if(drv && !(auState==AU_SPIN || auState==AU_STOP)) stray++; }
    printf("   finished %d in %.0f s, stray throttle ticks %d (%s)\n",!standAutoRunning(),(nowMs-t)/1000.0,stray,lastEvt); check(!standAutoRunning() && stray==0 && strstr(lastEvt,"AVG"),"G11 stand x8"); }
  printf("\n%s\n",fails?"SOME CHECKS FAILED":"ALL CHECKS PASSED");
}
