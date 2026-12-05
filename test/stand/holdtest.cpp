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
struct { bool commsActive=true; uint16_t motorRPM=0; float lineAmps=0, batteryVoltage=77, vehicleSpeed=0; } fd;
struct { bool brake=false; } fdCfg;
static uint16_t fdMem[256]; static bool fdMemHas(uint8_t){ return true; }
static bool quiet=true;
static void eventLog(const char* f, ...){ if(quiet) return; va_list a; va_start(a,f); printf("     [%7.2fs] ",nowMs/1000.0); vprintf(f,a); printf("\n"); va_end(a); }
static void testLog(const char*,const char*){}
static void toast(const char*){}
static void logStart(bool){}
#define STAND_HANDS_OFF 0.10f
volatile uint8_t standTestPct=0; volatile uint32_t standTestStartMs=0; volatile bool standCut=true; volatile bool standGroundRun=false; volatile float standGripPos=0; volatile bool guardLatch=false; volatile bool relayOn=true; volatile float standDrivePct=0; volatile uint32_t standBeatMs=0; static uint32_t fdMemMs[256];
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
static float rpmF=0, dz=3, gain=800, lagDrive=0; static uint32_t lastSample=0; static float peakTrue=0, cutTrue=0; static int wasSpin=0;
static void step(){
  nowMs+=10; standGripPos=0;
  float drv = (standTestPct && !standCut) ? fminf(fmaxf(standDrivePct,0.f),(float)standTestPct) : 0.f;
  lagDrive += (drv-lagDrive)*0.1f;                       // ~100 ms controller response
  float acc = lagDrive>dz ? (lagDrive-dz)*gain : 0.f;
  float fric = rpmF>0 ? 300 + 0.15f*rpmF : 0;
  rpmF += (acc - fric)*0.01f; if(rpmF<0) rpmF=0;
  if (auState==AU_SPIN) { wasSpin=1; if(rpmF>peakTrue) peakTrue=rpmF; } else if (wasSpin && auState==AU_STOP) { cutTrue=rpmF; wasSpin=0; }
  if (nowMs-lastSample>=220){ lastSample=nowMs; fdMemMs[0xE2]=nowMs; fd.motorRPM=(uint16_t)rpmF; }
  standAutoTick();
}
int main(){
  std::mt19937 rng(3); std::uniform_real_distribution<float> U(0,1);
  int fails=0;
  for (int p=0;p<3;p++){ standPresetIdx=p; float tgt=STAND_PRESETS[p].standRpm; float worst=0; int notSteady=0; float cutMin=1e9,cutMax=0, tMax=0;
    for (int k=0;k<200;k++){
      dz=1+5*U(rng); gain=300+1200*U(rng); rpmF=0; lagDrive=0; peakTrue=0; cutTrue=0; wasSpin=0;
      standAutoStart(0); auRun=1;            // single COAST run (spin-up behaviour)
      uint32_t t0=0; while(standAutoRunning() && auState!=AU_STOP) { step(); if(auState==AU_SPIN && !t0) t0=nowMs; }
      float ov=(peakTrue-tgt)/tgt; if(ov>worst) worst=ov;
      if (strstr(auCutWhy,"reached")!=auCutWhy) notSteady++;
      if(auCutRpm<cutMin) cutMin=auCutRpm; if(auCutRpm>cutMax) cutMax=auCutRpm; float ts=(nowMs-t0)/1000.f; if(ts>tMax) tMax=ts;
      standAutoStop("t"); for(int i=0;i<1000;i++) step(); }
    printf("target %4.0f rpm: 200 random controllers (deadzone 1-6%%, gain 300-1500 rpm/s/%%): reading at cut %4.0f..%4.0f rpm, worst overshoot %+3.0f%%, target missed %d, longest hold %.1f s\n",tgt,cutMin,cutMax,worst*100,notSteady,tMax);
    if (notSteady>0 || cutMin<tgt*0.95f || cutMax>tgt*1.45f || tMax>10.5f) fails++;
  }
  printf("%s\n",fails?"SOME CHECKS FAILED":"ALL CHECKS PASSED");
}
