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
static float simPitch=0; static float relPitchNow(){ return simPitch; }   // governor angle
static float sensorPitchNow(){ return simPitch; }                          // frame sensor's own angle (ANGLE TEST "raw"); same on the stand
static int beeps=0; static void auBeep(bool){ beeps++; }
static float simGyro=NAN; static float pitchGyroNow(){ return simGyro; }   // dash gyro angle (SH-2 only; NAN = not available)
#include "../../src/accel_tilt.cpp"   // wheel-acceleration tilt model (ANGLE TEST verdict)
#include "auto.inc"
// ---- plant ----
struct Plant { float start, gain, lag, drag0, drag1, regen, brakeDec; } P;
static float rpmF=0, eff=0, prevCmd=0; static bool regenOn=false, brakeHeld=false, e2Stop=false; static uint32_t lastE2=0;
static float maxDrive=0, maxRpm=0;
// frame-sensor model for the ANGLE TEST: angle = artDegPerG x longitudinal acceleration (0 = a perfect sensor) + noise
static bool gyroOn=false; static float artDegPerG=0, artTau=3.5f, simArt=0, noiseDeg=0; static std::mt19937 nrng(5); static bool riderBrakes=false; static uint32_t brakeNowAt=0; static int liftStops=0;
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
  { float aG = (rpmF>0 ? acc : 0)*0.0062f*0.44704f/9.81f;                 // rpm/s -> mph/s -> m/s^2 -> g
    simArt += (artDegPerG*aG - simArt)*0.01f/(artTau+0.01f);           // ride 53: the false tilt builds up over ~3.5 s
    std::uniform_real_distribution<float> N(-1,1); simPitch = simArt + (noiseDeg>0 ? noiseDeg*N(nrng) : 0.f);
    simGyro = gyroOn ? simPitch - simArt : NAN;                           // SH-2 gyro angle: true angle (+noise), no acceleration tilt
    if (standTestPct && standGroundRun && simPitch > 8.0f) { standTestPct=0; standCut=true; guardLatch=true; liftStops++; }   // throttle loop: front-lift stop (GND 8 deg)
    if (riderBrakes) { if (auGround==3 && auState==AU_SPIN && angPhase==ANG_BRAKE) { if(!brakeNowAt) brakeNowAt=nowMs; if(nowMs-brakeNowAt>=400) brakeHeld=true; }   // rider reacts in 0.4 s
                       else { brakeNowAt=0; if(!standAutoRunning()) brakeHeld=false; } } }
  fd.lineAmps = regenOn&&rpmF>50 ? -1.0f : eff*0.5f;
  fd.lastPacketTime=nowMs;
  if (!e2Stop && nowMs-lastE2>=220){ lastE2=nowMs; fdMemMs[0xE2]=nowMs; fd.motorRPM=(uint16_t)rpmF; fd.vehicleSpeed=rpmF*0.0062f; fdCfg.brake=brakeHeld; }
  accelTiltTick(nowMs, fd.motorRPM, fdMemMs[0xE2], fdMphPerRpm());
  standAutoTick();
}
static int fails=0; static void check(bool c,const char* m){ if(!c){ printf("  FAIL: %s  (last event: %s)\n",m,lastEvt); fails++; } }
static void reset(std::mt19937& rng){ std::uniform_real_distribution<float> U(0,1);
  P.start=2+4*U(rng); P.gain=30+90*U(rng); P.lag=100+150*U(rng); P.drag0=20+30*U(rng); P.drag1=0.03f+0.05f*U(rng); P.regen=120+120*U(rng); P.brakeDec=600;
  rpmF=0; eff=0; prevCmd=-1; regenOn=false; brakeHeld=false; e2Stop=false; maxDrive=0; maxRpm=0; fd.commsActive=true; relayOn=true; standGripPos=0;
  artDegPerG=0; artTau=3.5f; simArt=0; noiseDeg=0; riderBrakes=false; brakeNowAt=0; simPitch=0; gyroOn=false; simGyro=NAN; }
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
  // ---------------- ANGLE TEST ----------------
  auto fixedBike=[&](){ reset(rng); P.start=3; P.gain=30; P.lag=150; P.drag0=30; P.drag1=0.05f; P.regen=150; riderBrakes=true; noiseDeg=0.2f; };
  auto runAngle=[&](uint32_t maxMs){ standAutoStart(3); uint32_t t0=nowMs; while(standAutoRunning() && nowMs-t0<maxMs) step(); bool fin=!standAutoRunning(); if(!fin) standAutoStop("t"); brakeHeld=false; for(int i=0;i<300;i++) step(); return fin; };
  printf("A1. ANGLE TEST, good frame sensor, 200 random bikes: every run ends with a verdict, all ANGLE OK, throttle never over 35%%\n");
  { int notDone=0, capViol=0, notOk=0, noVerdict=0, beepBad=0; float worstOver=0, longest=0; float tgtA=angleTargetRpm();
    for(int k=0;k<200;k++){ reset(rng); riderBrakes=true; noiseDeg=0.3f; beeps=0; uint32_t t0=nowMs; bool fin=runAngle(120000); float t=(nowMs-t0)/1000.f-3.f;
      if(!fin) notDone++; if(maxDrive>35.01f) capViol++; float ov=maxRpm/tgtA; if(ov>worstOver) worstOver=ov; if(t>longest) longest=t;
      if(!strstr(lastEvt,"ANGLE TEST RESULT")) noVerdict++; else if(!strstr(lastEvt,"-> ANGLE OK")) notOk++; if(beeps!=2) beepBad++; }
    printf("   target %.0f rpm: unfinished %d, no verdict %d, false TILT %d, wrong beep count %d, throttle over 35%%: %d, top speed max %.2fx target, longest %.1f s\n",tgtA,notDone,noVerdict,notOk,beepBad,capViol,worstOver,longest);
    check(notDone==0 && noVerdict==0 && notOk==0 && beepBad==0 && capViol==0 && worstOver<1.35f,"A1 good sensor"); }
  quiet=false;
  printf("A2. ANGLE TEST, sensor drifts toward atan(a/g) over 3.5 s (ride 53): verdict ACCELERATION SHOWS AS TILT, correction removes it\n");
  { fixedBike(); artDegPerG=57.3f; bool fin=runAngle(120000);
    check(fin && strstr(lastEvt,"-> ACCELERATION SHOWS AS TILT") && maxDrive<=35.01f,"A2 artifact verdict");
    check(angSxx>0 && angSxy/angSxx>0.7 && fabs(angSxyC/angSxx)<0.3,"A2 correction must remove the tilt (raw gain > 0.7, corrected < 0.3)"); }
  quiet=true;
  printf("A2b. Same, sensor in SH-2 mode: the gyro angle is judged too and shows no tilt\n");
  { fixedBike(); artDegPerG=57.3f; gyroOn=true; bool fin=runAngle(120000); printf("   %s\n   toast: %s\n",lastEvt,auResult);
    check(fin && angGn>100 && angGxx>0 && fabs(angGxy/angGxx)<0.3 && strstr(auResult,"GYRO"),"A2b gyro angle gain < 0.3 and reported"); }

  printf("A3. Same bike, good sensor: verdict ANGLE OK\n");
  { fixedBike(); bool fin=runAngle(120000); printf("   %s\n",lastEvt); check(fin && strstr(lastEvt,"-> ANGLE OK"),"A3 good verdict");
    check(angSxx>0 && fabs(angSxy/angSxx)<0.3,"A3 clean sensor gain"); }
  printf("A4. Big fast artifact (40 deg per g, no lag): front-lift stop (8 deg) during BRISK -> test ends, INCOMPLETE logged, throttle never over 35%%\n");
  { fixedBike(); artDegPerG=40; artTau=0.01f; liftStops=0; bool fin=runAngle(120000); printf("   lift stops %d, %s\n",liftStops,lastEvt);
    check(fin && liftStops==1 && strstr(lastEvt,"INCOMPLETE") && strstr(lastEvt,"during BRISK") && maxDrive<=35.01f,"A4 front-lift stop"); }
  printf("A5. Brake squeezed while coasting after the gentle run -> stop, no brisk throttle afterwards\n");
  { fixedBike(); riderBrakes=false; standAutoStart(3); uint32_t t0=nowMs; while(!(auState==AU_SPIN && angPhase==ANG_COAST) && nowMs-t0<60000) step();
    for(int i=0;i<50;i++) step(); brakeHeld=true; for(int i=0;i<40;i++) step(); bool ended=!standAutoRunning(); brakeHeld=false; float mx=0; for(int i=0;i<500;i++){ step(); float c=(standTestPct&&!standCut)?standDrivePct:0; if(c>mx) mx=c; }
    printf("   ended %d, max test throttle after %.1f%% (%s)\n",ended,mx,lastEvt); check(ended && mx==0 && strstr(lastEvt,"INCOMPLETE"),"A5 brake in coast"); }
  printf("A6. Brake squeezed during the gentle run -> stop (brake = kill before BRAKE NOW)\n");
  { fixedBike(); riderBrakes=false; standAutoStart(3); while(auState!=AU_SPIN) step(); for(int i=0;i<200;i++) step(); brakeHeld=true; for(int i=0;i<40;i++) step();   // brake flag rides on the 220 ms rpm frame
    check(!standAutoRunning(),"A6 brake in gentle"); brakeHeld=false; for(int i=0;i<300;i++) step(); }
  printf("A7. Rider twists the throttle during BRISK -> stop\n");
  { fixedBike(); standAutoStart(3); uint32_t t0=nowMs; while(!(auState==AU_SPIN && angPhase==ANG_BRISK) && nowMs-t0<60000) step(); step(); standGripPos=0.3f; step();
    check(!standAutoRunning() && angPhase==ANG_BRISK,"A7 twist in brisk"); standGripPos=0; for(int i=0;i<300;i++) step(); }
  printf("A8. Controller link lost during BRISK -> soft ease-out (no snap, no regen jolt)\n");
  { fixedBike(); standAutoStart(3); uint32_t t0=nowMs; while(!(auState==AU_SPIN && angPhase==ANG_BRISK) && nowMs-t0<60000) step(); for(int i=0;i<10;i++) step(); fd.commsActive=false;
    uint32_t t=nowMs; float prev=1e9; bool rose=false; while(standAutoRunning() && nowMs-t<4000){ step(); float c=(standTestPct&&!standCut)?standDrivePct:0; if(c>prev+0.001f) rose=true; prev=c; }
    printf("   ended after %.2f s, throttle rose %d, regen jolt %d (%s)\n",(nowMs-t)/1000.0,rose,regenOn,lastEvt); check(!standAutoRunning() && !rose && !regenOn && nowMs-t<=1700,"A8 link soft stop"); fd.commsActive=true; for(int i=0;i<300;i++) step(); }
  printf("A9. STOP tapped while waiting for the brisk run -> stop\n");
  { fixedBike(); standAutoStart(3); uint32_t t0=nowMs; while(!(auState==AU_SPIN && angPhase==ANG_READY) && nowMs-t0<60000) step(); standAutoStop("stopped by rider"); float mx=0; for(int i=0;i<300;i++){ step(); float c=(standTestPct&&!standCut)?standDrivePct:0; if(c>mx) mx=c; }
    check(!standAutoRunning() && mx==0,"A9 stop tap"); }
  printf("\n%s\n",fails?"SOME CHECKS FAILED":"ALL CHECKS PASSED");
}
