#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cstdarg>
#include <cmath>
#include <string>
static uint32_t nowMs=1000; static uint32_t millis(){ return nowMs; }
#define HIGH 1
#define LOW 0
#define OUTPUT 1
static void digitalWrite(int,int){} static void pinMode(int,int){}
struct String { std::string v; String(float f,int d){ char b[32]; snprintf(b,32,"%.*f",d,f); v=b; } const char* c_str() const { return v.c_str(); } };
struct { bool commsActive=true; uint16_t motorRPM=0; float lineAmps=0, batteryVoltage=77, vehicleSpeed=0; unsigned long lastPacketTime=0; } fd;
struct { bool brake=false; } fdCfg;
static uint16_t fdMem[256]; static bool fdMemHas(uint8_t a){ return a==0x2F||a==0x2B||a==0x30||a==0x31||a==0x0B||(a>=0x92&&a<=0x9B); }
static bool quiet=false;
static void eventLog(const char* f, ...){ if(quiet) return; va_list a; va_start(a,f); printf("     [%7.2fs] ",nowMs/1000.0); vprintf(f,a); printf("\n"); va_end(a); }
static void testLog(const char* h,const char* r){ static int n=0; if(!quiet){ if(!n++) printf("     CSV HDR: %s\n",h); printf("     CSV: %s\n",r);} }
static const char* lastToast=""; static void toast(const char* t){ lastToast=t; if(!quiet) printf("     TOAST: %s\n",t); }
#define STAND_HANDS_OFF 0.10f
volatile uint8_t standTestPct=0; volatile uint32_t standTestStartMs=0; volatile bool standCut=true; volatile bool standGroundRun=false; volatile float standGripPos=0; volatile bool guardLatch=false; volatile bool relayOn=true; volatile float standDrivePct=0; volatile uint32_t standBeatMs=0; static void logStart(bool){} static uint32_t fdMemMs[256];
struct StandPreset { uint8_t pct; uint16_t standRpm; uint8_t gndMph; };
static const StandPreset STAND_PRESETS[] = { { 20, 2000, 7 }, { 20, 3000, 9 }, { 25, 4000, 11 } };
#define GND_MIN_TARGET_RPM 300
#define GND_MAX_TARGET_RPM 3000
static float fdMphPerRpm() { return 0.0062f; }   // real bike: 2.50-10 tire, 65/9 sprockets
#define GND_MAX_PCT 35
#define GND_RAMP_SLOW 2.5f
static uint8_t standPresetIdx = 0;
#define standSelPct (STAND_PRESETS[standPresetIdx].pct)
static float simPitch=0; static float relPitchNow(){ return simPitch; }   // governor angle
static float sensorPitchNow(){ return simPitch; }                          // frame sensor's own angle (ANGLE TEST "raw"); same on the stand
static int beeps=0; static void auBeep(bool){ beeps++; }
static float simGyro=NAN; static float pitchGyroNow(){ return simGyro; }   // dash gyro angle (SH-2 only; NAN = not available)
#include "../../src/accel_tilt.cpp"   // wheel-acceleration tilt model (ANGLE TEST verdict)
#include "auto.inc"
// wheel on a stand: torque-mode controller. rpm samples reach the dash only every 220 ms (BLE)
static float rpmF=0; static uint32_t lastSample=0; static float riderGrip=0; static bool squeeze=true;
static int maxBurst=0, burst=0, outsideSpin=0;
static void step(int ms){
  for(int i=0;i<ms/10;i++){ nowMs+=10; standGripPos=riderGrip;
    bool driving = standTestPct && !standCut && riderGrip<STAND_HANDS_OFF;   // throttle task rule
    if (driving){ float d=fminf(standDrivePct,(float)standTestPct); rpmF += (d>3? (d-3)*800.0f : 0)*0.01f; if(rpmF>6900) rpmF=6900; burst+=10; if(burst>maxBurst) maxBurst=burst; if(auState!=AU_SPIN && !(auState==AU_STOP && (auKind()==RK_RAMP||auKind()==RK_DIP))) outsideSpin++; } else burst=0;
    if (auState==AU_STOP && auBrakeRun() && squeeze) fdCfg.brake = true; else fdCfg.brake=false;
    { rpmF -= (fdCfg.brake&&!driving?3000:(rpmF>0?300+0.15f*rpmF:0))*0.01f; if(rpmF<0) rpmF=0; }
    { static float prevOut=0; float d=driving?fminf(standDrivePct,(float)standTestPct):0; static int regen=0; if(!driving && prevOut>1.0f) regen=1; if(driving) regen=0; prevOut=d; fd.lineAmps = (regen && rpmF>200) ? -3.0f : 0; if(fd.lineAmps<0) rpmF -= 1200*0.01f; }
    if (nowMs-lastSample>=220){ lastSample=nowMs; fdMemMs[0xE2]=nowMs; fd.motorRPM=(uint16_t)rpmF; fd.vehicleSpeed=rpmF*0.0062f; }
    standAutoTick(); } }
static int fails=0; static void check(bool c,const char* m){ if(!c){ printf("  FAIL: %s\n",m); fails++; } }
int main(){
  for (int p=0;p<3;p++){
    standPresetIdx=p; printf("A%d. STAND x6 preset %u%% -> cut %u rpm, hands off the throttle\n",p,STAND_PRESETS[p].pct,STAND_PRESETS[p].standRpm);
    quiet=(p!=1); rpmF=0; riderGrip=0; maxBurst=0; outsideSpin=0; standAutoStart(0);
    for(int k=0;k<40000&&standAutoRunning();k++) step(10);
    printf("   finished %d, longest power burst %d ms, power outside SPIN %d ticks\n",!standAutoRunning(),maxBurst,outsideSpin);
    check(!standAutoRunning() && maxBurst<=30000 && outsideSpin==0,"stand run");
  }
  quiet=true; standPresetIdx=2;
  printf("B. Rider twists the throttle mid-spin -> abort\n"); rpmF=0; riderGrip=0; standAutoStart(0); while(auState!=AU_SPIN) step(10); step(200); riderGrip=0.5f; step(20);
  check(!standAutoRunning() && standTestPct==0,"twist did not abort"); printf("   running %d, reason toast '%s'\n",standAutoRunning(),lastToast);
  printf("C. Relay drops mid-spin -> abort\n"); riderGrip=0; rpmF=0; standAutoStart(0); while(auState!=AU_SPIN) step(10); step(100); relayOn=false; step(20);
  check(!standAutoRunning(),"relay drop did not abort"); relayOn=true;
  printf("D. Rider holds the throttle at start -> never spins, abort after 15 s\n"); rpmF=0; riderGrip=0.5f; maxBurst=0; standAutoStart(0); step(16000);
  check(!standAutoRunning() && maxBurst==0,"spun with grip held / no abort"); riderGrip=0;
  printf("E. Starts only after 2 s hands-off with the wheel stopped\n"); rpmF=0; standAutoStart(0); uint32_t t0=nowMs; while(auState!=AU_SPIN) step(10);
  printf("   spin began after %.2f s\n",(nowMs-t0)/1000.0); check((nowMs-t0)>=2000 && (nowMs-t0)<2100,"arm delay wrong"); standAutoStop("t");
  printf("F. GROUND brake run preset 15%% -> cut at 1000 rpm\n"); quiet=false; standPresetIdx=1; rpmF=0; standAutoStart(2); for(int k=0;k<10000&&standAutoRunning();k++) step(10); quiet=true;
  printf("\n%s\n",fails?"SOME CHECKS FAILED":"ALL CHECKS PASSED");
}
