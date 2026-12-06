#include <cmath>
#include <cstdio>
#include <cstdint>
#include <random>
using std::isfinite;
template<class T,class L,class H> T constrain(T v, L lo, H hi){ return v<lo?lo:(v>hi?hi:v); }
static uint32_t nowMs=1000; static uint32_t millis(){ return nowMs; }
#define THROTTLE_DIV_TOP_OHMS 10000.0f
#define THROTTLE_DIV_BOT_OHMS 10000.0f
#define DAC_SUPPLY_V 5.0f
#define DAC_MAX_OUT_V (DAC_SUPPLY_V - 0.10f)
#define HALL_REST_V 0.85f
#define HALL_FULL_V 4.20f
#define HALL_DEADBAND_V 0.15f
#define GRIP_ADC_N 5
#define GRIP_ADC_GAP_US 150
static void delayMicroseconds(int){}
volatile float dbgGripMaxV=0, dbgDacMaxV=0, dbgGripRawMaxV=0;
#define THROTTLE_FAULT_HI_V 4.85f
#define THROTTLE_ADC_CEIL_V 3.00f
#define IMU_STALE_MS 100
#define GOV_LOOKAHEAD_S 0.15f
#define HOLD_ENGAGE_BELOW 9.0f
#define HOLD_EXIT_DEG 4.0f
#define HOLD_EXIT_REQ 0.12f
#define HOLD_KP 0.020f
#define HOLD_KD 0.015f
#define HOLD_KI 0.200f
#define HOLD_BASE 0.65f
#define HOLD_I_MIN 0.05f
#define HOLD_I_MAX 0.85f
#define HOLD_CUT_LEAD_S 0.15f
#define GOV_CEILING_DEG 23.0f
#define CEIL_LEAD_S 0.25f
#define CEIL_COAST_DECEL 1.0e9f
#define CEIL_MIN_DEG 5.0f
static bool ceilingCut=false;
#define GOV_MODE_LIMIT 0
#define GOV_MODE_HOLD 1
#define GOV_MODE_OBSERVE 2
#define OBSERVE_NET_DEG 30.0f
static void popSample(float,float,float,float){}
static uint8_t govMode=0; static float holdTargetDeg=15; static bool holdActive=false;
// HOLD speed limit (copies of main.cpp's values - keep in step)
#define HOLD_LATCH_MIN_DEG 5.0f
#define HOLD_LETDOWN_DPS 8.0f
#define HOLD_LETDOWN_KD 0.05f
#define HOLD_LETDOWN_END 0.0f
#define HOLD_LETDOWN_EXIT 1.0f
#define HOLD_SPEED_STALE_MS 700
#define HOLD_NOSPEED_MS 1000
static uint8_t holdMaxMph=0; static volatile float holdMphNow=NAN; static volatile uint32_t holdMphMs=0;
static volatile bool holdLetDown=false; static volatile uint8_t holdLetDownMsg=0; static volatile float holdLetDownMph=0, holdLetDownDeg=0;
#define GOV_RATE_TAU_S 0.05f
#define GOV_GYRO_TAU_S 0.02f
#define GOV_TRIM_ZONE_DEG 5.0f
#define GOV_LEAD_FREE_DPS 20.0f
#define GOV_RETURN_S 0.5f
#define GOV_LEAD_MIN_DEG 4.0f
#define GOV_ZONE_FLOOR_DEG 8.0f
float govRateDps=0; static float govPredicted=0; volatile bool govRateFromGyro=false;
// gyro pitch rate (SH-2 mode, proven): off = the governor differences the angle, as before
static bool simGyroOn=false; static float simGyroDps=0, simGyroNoise=0; static unsigned gyroSeed=1;
static bool govGyroRate(float& d){ if(!simGyroOn) return false; gyroSeed=gyroSeed*1103515245u+12345u; float u=((gyroSeed>>8)&0xFFFF)/32767.5f-1.0f; d=simGyroDps+simGyroNoise*u; return true; }
#define DAC_FRESH_MS 80
#define RELAY_EN_PIN 40
#define HIGH 1
#define LOW 0
static float simThrottleV=0.85f; static int relay=0;
// sensor-data crosstalk: the first simSpikeN ADC samples of each throttle run read simSpikeV instead
static int simSpikeN=0, simSampleI=0; static float simSpikeV=0;
static int analogReadMilliVolts(int){ float v=(simSampleI++<simSpikeN ? simSpikeV : simThrottleV)*10.0f/20.0f; if(v>3.10f) v=3.10f; return (int)(v*1000.0f); }
static void digitalWrite(int,int v){ relay=v; }
static float thStartVolts(){ return 1.15f; } static float dacIdleVolts(){ return 0.85f; }
static bool throttleBypass=false; static float simThEnd=3.9f; static float thEndVolts(){ return simThEnd; } static int FDI_TH_END=-1; static float fdVal(int, float d){ return d; }
static void eventLog(const char* f, ...){ }
const char* toastMessage; bool showSaveToast; uint32_t toastTimer;
float lastReqV,lastThrottleV,lastDacV; bool wheelieGovEnabled=false; float targetPitchCut=26;
bool imuReady=true; volatile uint32_t imuBeatMs=1000; bool dacOk=true; volatile uint32_t dacLastOkMs=1000;
volatile bool guardLatch=false; volatile uint16_t dacIdleCodeCache=0, dacTargetCode=0; volatile uint32_t throttleBeatMs=0;
#define THROTTLE_IN_PIN 18
#define STAND_FRONT_UP_DEG 5.0f
#define GND_FRONT_UP_DEG 8.0f
volatile bool standGroundRun = false;
volatile float gripSteadyV = 0;
#define STAND_MAX_MS 240000UL
#define STAND_HANDS_OFF 0.10f
#define GRIP_MIN_VALID_V 0.30f
volatile bool relayOn=false; static inline void relaySet(bool on){ digitalWrite(RELAY_EN_PIN,on?HIGH:LOW); relayOn=on; }
#define STAND_HARD_MS 30000UL
#define STAND_BEAT_MS 800UL
volatile uint32_t standBeatMs=0;
volatile uint8_t standTestPct=0; volatile uint32_t standTestStartMs=0; volatile bool standTestOffMsg=false; volatile bool standCut=true; volatile float standDrivePct=0; volatile float standGripPos=0;
static volatile uint8_t riderPowerPct=100;   // RIDERS max power (main.cpp)
#define RIDER_PWR_MIN 30
#include "throttle.inc"
static float dacV(){ return dacTargetCode/4095.0f*5.0f; }
static float outV(){ return relay ? dacV() : simThrottleV; }  // what the CONTROLLER sees
static int fails=0;
static void check(bool c,const char* m){ if(!c){ printf("  FAIL: %s\n",m); fails++; } }
static bool beatAlive=true;
static void tick(float thrV, float pitch, int n=1){ for(int i=0;i<n;i++){ nowMs+=10; if(beatAlive) standBeatMs=nowMs; imuBeatMs=nowMs; dacLastOkMs=nowMs; simThrottleV=thrV; simSampleI=0; readThrottleAndDriveDAC(pitch);} }
int main(){
  printf("0. Before the DAC is proven at boot (relay off): what does the controller get?\n");
  dacOk=false; for(int i=0;i<5;i++){ nowMs+=10; imuBeatMs=nowMs; simThrottleV=4.2f; readThrottleAndDriveDAC(0);} 
  printf("   relay %d, controller sees %.2f V (RAW: stock path during boot - architecture limit)\n",relay,outV()); dacOk=true;
  printf("1. Power-up with throttle held open -> must stay idle until released\n");
  tick(4.2f,0,50); check(outV()<0.9f,"held-open throttle at boot gave power"); printf("   out %.2f V while held\n",outV());
  tick(0.85f,0,40); tick(4.2f,0,5); check(outV()>3.5f,"no throttle after release+twist"); printf("   after release and twist: %.2f V\n",outV());
  printf("1b. Full twist at 4.40 V must NOT fault\n"); tick(0.85f,0,40); tick(4.40f,0,50); check(outV()>3.5f,"4.4 V full twist faulted"); printf("   out %.2f V\n",outV());
  printf("2. Throttle signal pulled to 5 V (broken throttle ground) - ADC saturates at 3.1 V\n");
  tick(5.0f,0,5); check(outV()<0.9f,"5V signal turned into throttle"); printf("   out %.2f V\n",outV());
  tick(4.2f,0,20); check(outV()<0.9f,"came back without release"); tick(0.85f,0,40); tick(2.5f,0,3); check(outV()>1.5f,"did not recover after release"); printf("   recovered after release: %.2f V\n",outV());
  printf("3. Governor on, cut 26: full throttle at various angles\n"); wheelieGovEnabled=true;
  for(float p: {0.f,15.f,16.f,20.f,25.f,25.9f,26.f,40.f}){ tick(4.2f,p,2); printf("   pitch %4.1f -> %.2f V\n",p,outV()); }
  tick(4.2f,30,1); check(outV()<0.9f,"no cut above cutoff");
  printf("4. Angle sensor stops updating (gov on)\n");
  tick(0.85f,0,40); tick(3.0f,0,3); float before=outV();
  for(int i=0;i<20;i++){ nowMs+=10; dacLastOkMs=nowMs; simThrottleV=3.0f; readThrottleAndDriveDAC(0);} // imuBeat frozen
  check(outV()<0.9f,"stale IMU still gave throttle"); printf("   before %.2f V, IMU frozen -> %.2f V\n",before,outV());
  printf("   NaN angle -> "); tick(0.85f,0,40); tick(3.0f,NAN,3); printf("%.2f V\n",outV()); check(outV()<0.9f,"NaN angle passed throttle");
  printf("5. Guard trip (loop stalled) -> idle until release\n");
  tick(0.85f,0,40); tick(3.0f,0,3); guardLatch=true; tick(3.0f,0,30); check(outV()<0.9f,"resumed throttle without release after guard"); printf("   after stall, still holding: %.2f V\n",outV());
  tick(0.85f,0,40); tick(3.0f,0,2); printf("   released and twisted: %.2f V\n",outV());
  printf("6. DAC stops answering -> relay off; DAC back -> idle until release\n");
  for(int i=0;i<20;i++){ nowMs+=10; imuBeatMs=nowMs; simThrottleV=3.0f; readThrottleAndDriveDAC(0);} check(relay==0,"relay stayed on with dead DAC"); printf("   relay %d -> controller sees RAW rider throttle %.2f V (stock path, governor bypassed)\n",relay,outV());
  tick(3.0f,0,10); check(relay==1 && outV()<0.9f,"DAC back but throttle resumed without release"); printf("   DAC back: relay %d out %.2f V\n",relay,outV());
  printf("8. Look-ahead + gradual return (gov on, cut 25, throttle pinned)\n"); wheelieGovEnabled=true; targetPitchCut=25;
  tick(0.85f,0,40); tick(4.2f,0,20);
  { float firstTrim=-1, firstCut=-1; for(int i=0;i<=50;i++){ float p=i*0.6f; tick(4.2f,p,1); float o=outV(); if(firstTrim<0 && o<3.80f) firstTrim=p; if(firstCut<0 && o<0.9f) firstCut=p; }
    printf("   FAST pop 60 deg/s: trimming starts at %.1f deg, full cut at %.1f deg (cutoff 25)\n",firstTrim,firstCut); check(firstCut>0 && firstCut<25,"fast pop not cut before 25"); }
  { float t0=-1; tick(4.2f,30,5); for(int i=0;i<200;i++){ tick(4.2f,0,1); if(t0<0 && outV()>3.85f*0.9f){ t0=(i+1)*0.01f; } }
    printf("   front DROPS to 0 with throttle pinned: back to 90%% power after %.2f s (was instant)\n",t0); check(t0>0.3f,"return not gradual"); }
  tick(0.85f,0,60); tick(4.2f,0,30);
  { float firstTrim=-1, firstCut=-1; for(int i=0;i<=300;i++){ float p=i*0.1f; tick(4.2f,p,1); float o=outV(); if(firstTrim<0 && o<3.80f) firstTrim=p; if(firstCut<0 && o<0.9f) firstCut=p; }
    printf("   SLOW lift 10 deg/s: trimming starts at %.1f deg, full cut at %.1f deg\n",firstTrim,firstCut); }
  { tick(0.85f,0,60); tick(4.2f,0,30); tick(4.2f,20,30); float o1=outV(); tick(4.2f,22,1); float o2=outV();
    printf("   re-rise during return: %.2f V -> %.2f V (cutting stays instant)\n",o1,o2); }
  { tick(0.85f,0,60); tick(4.2f,0,30); tick(4.2f,22,30); float a=outV(); tick(4.2f,18,1); float b=outV();
    printf("   inside the zone, front sinks 22->18 deg: %.2f V -> %.2f V in 10 ms (feathering responds instantly)\n",a,b); check(b>a+0.5f,"zone feather too slow"); }
  { tick(0.85f,0,60); tick(4.2f,0,30); float ro=0; tick(4.2f,30,10); tick(0.85f,0,5); tick(4.2f,0,2); ro=outV();
    printf("   roll off then twist again after a cut: %.2f V within 20 ms (full pop available; 2 runs = grip filter)\n",ro); check(ro>3.5f,"re-pop not instant"); }
  printf("9. REPRO: riding level, throttle pinned, frame vibration +/-1.5 deg (gov on, cut 25)\n");
  { tick(0.85f,0,40); tick(4.2f,0,30); srand(7); int low=0; float minO=9; for(int i=0;i<500;i++){ float p=((rand()%3001)-1500)/1000.0f; tick(4.2f,p,1); float o=outV(); if(o<3.7f) low++; if(o<minO) minO=o; }
    printf("   samples below full power: %d of 500 (min %.2f V)\n",low,minO); check(low<10,"vibration triggers the governor on level ground"); }
  printf("10. REPRO: front lands after a short pop, bounces, throttle pinned\n");
  { tick(0.85f,0,40); tick(4.2f,0,20); for(int i=0;i<=20;i++) tick(4.2f,i*1.0f,1); for(int i=20;i>=0;i--) tick(4.2f,(float)i,1);
    float b[]={-3,2,5,-1,3,0,1,0}; for(float p:b) tick(4.2f,p,1); int ms=0; while(outV()<3.7f && ms<3000){ tick(4.2f,0,1); ms+=10; }
    printf("   time to full power after landing: %d ms\n",ms); }
  printf("11. Cutoff set LOW (10 deg): level riding with frame at +3 deg, throttle pinned\n");
  { targetPitchCut=10; tick(0.85f,0,40); tick(4.2f,3,50); printf("   output %.2f V (full = 3.85)\n",outV()); check(outV()>3.8f,"low cutoff trims level riding"); targetPitchCut=25; }
  printf("12. Controller Throttle High = 3.2 V (this FarDriver): full twist must stay under it\n");
  { simThEnd=3.2f; wheelieGovEnabled=false; tick(0.85f,0,40); tick(4.68f,0,30); printf("   full twist (hall 4.68 V) -> DAC %.2f V (Throttle High 3.20)\n",outV()); check(outV()<=3.2f && outV()>3.0f,"DAC exceeds Throttle High"); simThEnd=3.9f; wheelieGovEnabled=true; }
  printf("13. Dash BYPASS: relay off, controller gets the rider's raw throttle\n");
  { tick(0.85f,0,40); throttleBypass=true; tick(4.1f,0,10); printf("   bypass: relay %d, controller sees %.2f V (raw)\n",relay,outV()); check(relay==0,"bypass left relay on");
    throttleBypass=false; guardLatch=true; tick(4.1f,0,20); printf("   bypass off, throttle still held: relay %d out %.2f V (idle until release)\n",relay,outV()); check(outV()<0.9f,"leaving bypass gave power without release");
    tick(0.85f,0,40); tick(4.1f,0,5); printf("   released and twisted: %.2f V\n",outV()); check(outV()>3.5f,"no throttle after bypass exit"); }
  printf("14. REPLAY ride_0007 pops (cut 25, throttle held pinned): where does the dash trim / cut?\n");
  { struct P{const char* n; float t[10]; float a[10]; int k;};
    P ps[]={{"78s snap (peak 62.8)",{77.10,77.20,77.33,77.43,77.56,77.70,77.86,78.08},{6.2,6.0,8.8,12.6,17.9,27.2,42.6,62.8},8},
            {"104s snap (peak 62.2)",{103.81,103.91,104.06,104.30,104.44,104.62},{-0.8,1.7,10.4,22.3,36.8,62.2},6},
            {"45s easy pop (peak 23)",{44.07,44.19,44.37,44.49,44.62,44.77,44.90},{4.0,6.6,11.1,13.5,15.6,20.1,23.0},7},
            {"144s easy pop (peak 20.8)",{143.83,144.01,144.22,144.34,144.49,144.62},{4.4,8.6,12.1,14.9,17.8,20.8},6}};
    for(auto&q:ps){ wheelieGovEnabled=true; targetPitchCut=25; tick(0.85f,0,60); tick(4.3f,q.a[0],30);
      float trim=-1,cutA=-1;
      for(int i=0;i+1<q.k;i++){ int n=(int)((q.t[i+1]-q.t[i])*100+0.5f); for(int j=0;j<n;j++){ float a=q.a[i]+(q.a[i+1]-q.a[i])*j/n; tick(4.3f,a,1); float o=outV(); if(trim<0&&o<3.75f) trim=a; if(cutA<0&&o<0.9f) cutA=a; } }
      printf("   %-26s trim starts %5.1f deg, full cut %5.1f deg\n",q.n,trim,cutA); } }
  printf("15. WHEELIE HOLD on a simulated bike (target 12, cutoff 17 = the setting ridden 2026-12-04; was 15/25, which sits above the 22 deg ceiling)\n");
  { // plant: alpha = A*u_lagged - G*sin(balance - angle); controller lag tau
    // plant fitted to ride_0007: front falls back at ~430 deg/s^2 from 55 deg, rises 150-200 deg/s^2 on full power
    struct Case{const char* n; float A,tau,bal,G;} cs[]={{"nominal",1300,0.15f,80,1000},{"strong motor",1700,0.15f,80,1000},{"weak motor",1050,0.15f,80,1000},{"slow controller",1300,0.30f,80,1000},{"heavier front",1300,0.15f,80,1150},{"balance pt 60",1300,0.15f,60,1000},{"ride 71 fit",1403,0.11f,32.7f,1903}};
    for(auto&c:cs){ govMode=GOV_MODE_HOLD; holdTargetDeg=12; targetPitchCut=17; wheelieGovEnabled=true; tick(0.85f,0,60);
      float th=0,w=0,ul=0,G=c.G; float peak=0,minAfter=99,sum=0,sum2=0; int n=0; bool landed=false;
      for(int k=0;k<600;k++){ tick(4.3f,th,1); float v=outV(); float u=v<1.16f?0:(v-1.15f)/(3.85f-1.15f); ul+=(u-ul)*(0.01f/c.tau);
        float a=c.A*ul - G*sinf((c.bal-th)*3.14159f/180); if(th<=0&&a<0){a=0;w=0;} w+=a*0.01f; th+=w*0.01f; if(th<0){th=0;w=0;}
        if(th>peak) peak=th; if(k>200){ if(th<minAfter)minAfter=th; sum+=th; sum2+=th*th; n++; if(th<1) landed=true; } }
      float mean=sum/n, sd=sqrtf(fmaxf(0,sum2/n-mean*mean));
      printf("   %-18s peak %5.1f  then holds %5.1f +/- %4.1f deg (min %5.1f)%s\n",c.n,peak,mean,sd,minAfter,landed?"  LANDED":""); check(peak<22.0f,"hold went well past cutoff (more than 5 deg)"); }
    govMode=GOV_MODE_LIMIT; }
  printf("16. %.0f DEG CEILING, replaying every logged pop (governor OFF, so only the ceiling acts):\n", GOV_CEILING_DEG);
  { struct P{const char* n; float t[12]; float a[12]; int k; float peak;};
    P ps[]={{"ride5 274s (82)",{273.64,273.79,273.96,274.07,274.20,274.34,274.48,274.69},{1.5,3.7,13.0,16.7,21.8,32.3,53.0,82.3},8,82.3f},
            {"ride7 78s (63)",{77.10,77.20,77.33,77.43,77.56,77.70,77.86,78.08},{6.2,6.0,8.8,12.6,17.9,27.2,42.6,62.8},8,62.8f},
            {"ride7 104s (62)",{103.81,103.91,104.06,104.30,104.44,104.62},{-0.8,1.7,10.4,22.3,36.8,62.2},6,62.2f},
            {"ride8 322s (56)",{320.93,321.10,321.34,321.50,321.66,321.88},{3.8,10.0,22.6,31.7,43.0,56.4},6,56.5f},
            {"ride8 340s (54)",{339.43,339.55,339.70,339.80,339.91,340.05,340.19,340.36},{0.3,3.0,7.9,10.4,15.0,21.7,32.6,53.7},8,53.7f},
            {"ride8 216s (37)",{215.21,215.39,215.50,215.65,215.79,215.94,216.11},{5.2,11.6,15.1,19.8,25.7,34.2,37.4},7,37.4f},
            {"ride7 45s (23)",{44.07,44.19,44.37,44.49,44.62,44.77,44.90},{4.0,6.6,11.1,13.5,15.6,20.1,23.0},7,23.0f},
            {"ride7 144s (21)",{143.83,144.01,144.22,144.34,144.49,144.62},{4.4,8.6,12.1,14.9,17.8,20.8},6,20.8f}};
    for(auto&q:ps){ wheelieGovEnabled=false; tick(0.85f,0,60); tick(4.3f,q.a[0],30); float cutA=-1;
      for(int i=0;i+1<q.k;i++){ int n=(int)((q.t[i+1]-q.t[i])*100+0.5f); for(int j=0;j<n;j++){ float a=q.a[i]+(q.a[i+1]-q.a[i])*j/n; tick(4.3f,a,1); if(cutA<0&&outV()<0.9f) cutA=a; } }
      printf("   %-18s real peak %5.1f -> ceiling cuts at %s", q.n, q.peak, cutA<0?"never (left alone)\n":"");
      if(cutA>=0) printf("%4.1f deg\n",cutA);
      if(q.peak>45) check(cutA>0&&cutA<GOV_CEILING_DEG+1,"ceiling too late for a >45 snap"); else if(q.peak<25) check(cutA<0||cutA>=GOV_CEILING_DEG-10,"ceiling cut an easy lift too early"); }
    wheelieGovEnabled=true; }
  printf("17. LIMIT: front sinks mid-air (from 24 to 8 deg) with throttle pinned after a trim\n");
  { wheelieGovEnabled=true; govMode=GOV_MODE_LIMIT; targetPitchCut=30; tick(0.85f,0,60); tick(4.3f,0,20);
    for(int i=0;i<30;i++) tick(4.3f,i*0.8f,1); float a=outV();
    for(int i=0;i<16;i++) tick(4.3f,24-i,1); float b=outV();
    printf("   at 24 deg: %.2f V, sunk to 8 deg in 160 ms: %.2f V (instant catch, no ramp)\n",a,b); check(b>3.7f,"mid-air catch is ramped");
    tick(4.3f,8,1); for(int i=0;i<8;i++) tick(4.3f,8-i,1); tick(4.3f,0,1); float c=outV(); tick(4.3f,0,25); float d=outV();
    printf("   landed after a full cut path: right away %.2f V, 0.25 s later %.2f V\n",c,d); targetPitchCut=25; }
  printf("18. GYRO RATE (SH-2, proven): the same logged pops with the rate measured by the gyro\n");
  { struct P{const char* n; float t[12]; float a[12]; int k; float peak;};
    P ps[]={{"ride5 274s (82)",{273.64,273.79,273.96,274.07,274.20,274.34,274.48,274.69},{1.5,3.7,13.0,16.7,21.8,32.3,53.0,82.3},8,82.3f},
            {"ride7 78s (63)",{77.10,77.20,77.33,77.43,77.56,77.70,77.86,78.08},{6.2,6.0,8.8,12.6,17.9,27.2,42.6,62.8},8,62.8f},
            {"ride7 104s (62)",{103.81,103.91,104.06,104.30,104.44,104.62},{-0.8,1.7,10.4,22.3,36.8,62.2},6,62.2f},
            {"ride8 322s (56)",{320.93,321.10,321.34,321.50,321.66,321.88},{3.8,10.0,22.6,31.7,43.0,56.4},6,56.5f},
            {"ride8 340s (54)",{339.43,339.55,339.70,339.80,339.91,340.05,340.19,340.36},{0.3,3.0,7.9,10.4,15.0,21.7,32.6,53.7},8,53.7f},
            {"ride8 216s (37)",{215.21,215.39,215.50,215.65,215.79,215.94,216.11},{5.2,11.6,15.1,19.8,25.7,34.2,37.4},7,37.4f},
            {"ride7 45s (23)",{44.07,44.19,44.37,44.49,44.62,44.77,44.90},{4.0,6.6,11.1,13.5,15.6,20.1,23.0},7,23.0f},
            {"ride7 144s (21)",{143.83,144.01,144.22,144.34,144.49,144.62},{4.4,8.6,12.1,14.9,17.8,20.8},6,20.8f}};
    // run one pop: mode 0 = angle rate, 1 = gyro, 2 = gyro + 15 deg/s vibration noise, 3 = gyro drops out halfway
    auto run=[&](const P& q, bool gov, int mode, float& trim, float& cutA){
      wheelieGovEnabled=gov; govMode=GOV_MODE_LIMIT; targetPitchCut=25; simGyroOn=false; simGyroNoise=0; tick(0.85f,0,60);
      simGyroOn=(mode>0); simGyroNoise=(mode==2)?15.0f:0.0f; simGyroDps=0; tick(4.3f,q.a[0],30);
      trim=-1; cutA=-1;
      for(int i=0;i+1<q.k;i++){ int n=(int)((q.t[i+1]-q.t[i])*100+0.5f); float slope=(q.a[i+1]-q.a[i])/(q.t[i+1]-q.t[i]);
        if(mode==3 && i==q.k/2) simGyroOn=false;
        for(int j=0;j<n;j++){ float a=q.a[i]+(q.a[i+1]-q.a[i])*j/n; simGyroDps=slope; tick(4.3f,a,1); float o=outV(); if(trim<0&&o<3.75f) trim=a; if(cutA<0&&o<0.9f) cutA=a; } }
      simGyroOn=false; simGyroNoise=0; };
    printf("   LIMIT, cut 25 (trim / full cut, deg):     angle rate     gyro rate   gyro+noise  gyro lost halfway\n");
    for(auto&q:ps){ float t0,c0,t1,c1,t2,c2,t3,c3; run(q,true,0,t0,c0); run(q,true,1,t1,c1); run(q,true,2,t2,c2); run(q,true,3,t3,c3);
      printf("   %-18s %20.1f/%4.1f %8.1f/%4.1f %8.1f/%4.1f %8.1f/%4.1f\n",q.n,t0,c0,t1,c1,t2,c2,t3,c3);
      if(q.peak<25){ check((c1<0||c1>=GOV_CEILING_DEG-10) && (c2<0||c2>=GOV_CEILING_DEG-10) && (c3<0||c3>=GOV_CEILING_DEG-10),"easy lift (under the cutoff) fully cut too early with the gyro rate"); continue; }
      check(c1>0 && c1<=c0+0.5f,"gyro rate cut later than the angle rate");
      check(c2>0 && c2<=25.5f,"gyro + vibration: full cut missing or past the cutoff");
      check(c3>0 && c3<=fmaxf(c0,c1)+0.5f,"gyro lost mid-pop: cut later than either source alone"); }
    printf("   CEILING only (governor OFF):                angle rate     gyro rate   gyro+noise\n");
    for(auto&q:ps){ float t,c0,c1,c2; run(q,false,0,t,c0); run(q,false,1,t,c1); run(q,false,2,t,c2);
      printf("   %-18s real peak %5.1f %13.1f %13.1f %12.1f\n",q.n,q.peak,c0,c1,c2);
      if(q.peak>45){ check(c1>0&&c1<GOV_CEILING_DEG+1,"gyro: ceiling too late for a >45 snap"); check(c2>0&&c2<GOV_CEILING_DEG+1,"gyro+noise: ceiling too late for a >45 snap"); }
      else if(q.peak<25){ check(c1<0||c1>=GOV_CEILING_DEG-10,"gyro: ceiling cut an easy lift too early"); check(c2<0||c2>=GOV_CEILING_DEG-10,"gyro+noise: ceiling cut an easy lift too early"); } }
    struct Case{const char* n; float A,tau,bal,G;} cs[]={{"nominal",1300,0.15f,80,1000},{"strong motor",1700,0.15f,80,1000},{"weak motor",1050,0.15f,80,1000},{"slow controller",1300,0.30f,80,1000},{"heavier front",1300,0.15f,80,1150},{"balance pt 60",1300,0.15f,60,1000},{"ride 71 fit",1403,0.11f,32.7f,1903}};
    printf("   WHEELIE HOLD (target 12, cutoff 17) with the gyro rate (+15 deg/s noise):\n");
    for(auto&c:cs){ govMode=GOV_MODE_HOLD; holdTargetDeg=12; targetPitchCut=17; wheelieGovEnabled=true; simGyroOn=false; tick(0.85f,0,60);
      simGyroOn=true; simGyroNoise=15.0f;
      float th=0,w=0,ul=0,G=c.G; float peak=0,minAfter=99,sum=0,sum2=0; int n=0; bool landed=false;
      for(int k=0;k<600;k++){ simGyroDps=w; tick(4.3f,th,1); float v=outV(); float u=v<1.16f?0:(v-1.15f)/(3.85f-1.15f); ul+=(u-ul)*(0.01f/c.tau);
        float a=c.A*ul - G*sinf((c.bal-th)*3.14159f/180); if(th<=0&&a<0){a=0;w=0;} w+=a*0.01f; th+=w*0.01f; if(th<0){th=0;w=0;}
        if(th>peak) peak=th; if(k>200){ if(th<minAfter)minAfter=th; sum+=th; sum2+=th*th; n++; if(th<1) landed=true; } }
      float mean=sum/n, sd=sqrtf(fmaxf(0,sum2/n-mean*mean));
      printf("   %-18s peak %5.1f  then holds %5.1f +/- %4.1f deg (min %5.1f)%s\n",c.n,peak,mean,sd,minAfter,landed?"  LANDED":""); check(peak<22.0f,"gyro: hold went well past cutoff (more than 5 deg)"); }
    simGyroOn=false; simGyroNoise=0; govMode=GOV_MODE_LIMIT; wheelieGovEnabled=true; targetPitchCut=25; }
  printf("8. STAND TEST power: only during a run (standCut clear) and only with the grip RELEASED\n");
  { wheelieGovEnabled=true; tick(0.85f,0,40); standTestPct=25; standDrivePct=25; standTestStartMs=nowMs; standCut=true;
    float exp25=1.15f+0.25f*(3.85f-1.15f);
    tick(0.85f,0,30); printf("   armed, not spinning (cut), grip released: %.2f V (must idle)\n",outV()); check(outV()<0.9f,"power without a run");
    standCut=false; tick(0.85f,0,20); printf("   SPIN, grip released: %.2f V (expect %.2f)\n",outV(),exp25); check(fabsf(outV()-exp25)<0.05f,"25%% not exact");
    tick(2.5f,0,1); tick(0.85f,0,5); printf("   one 10 ms noise spike to 2.5 V: test %s, out %.2f V\n",standTestPct?"still on":"OFF",outV()); check(standTestPct!=0 && fabsf(outV()-exp25)<0.05f,"single ADC spike ended the test");
    tick(0.0f,0,1); tick(0.85f,0,5); printf("   one 0.00 V glitch: test %s\n",standTestPct?"still on":"OFF"); check(standTestPct!=0,"0 V glitch ended the test");
    tick(2.5f,0,2); tick(0.85f,0,5); printf("   two spikes in a row: test %s\n",standTestPct?"still on":"OFF"); check(standTestPct!=0,"two-sample spike ended the test");
    tick(2.5f,0,4); printf("   rider twists to 2.5 V (40 ms): test %s, out %.2f V\n",standTestPct?"STILL ON":"off",outV()); check(standTestPct==0 && outV()<0.9f,"twist did not end test");
    tick(4.2f,0,20); check(outV()<0.9f,"jumped to the rider's grip after the test ended");
    tick(0.85f,0,40); tick(2.0f,0,5); printf("   after release + twist: %.2f V (normal throttle)\n",outV());
    tick(0.85f,0,40); standTestPct=25; standDrivePct=25; standCut=false; beatAlive=false; standBeatMs=nowMs; int onTicks=0; for(int k=0;k<1500;k++){ tick(0.85f,0,1); if(outV()>0.9f) onTicks++; }
    printf("   loop() never cuts (stalled): power lasted %d ms, standCut now %d\n",onTicks*10,standCut); check(onTicks*10<=850 && standCut,"sequencer-stall backstop failed"); beatAlive=true;
    standTestPct=25; standDrivePct=25; standCut=false; tick(0.85f,6.0f,2); printf("   front lifts 6 deg: test %s, out %.2f V\n",standTestPct?"STILL ON":"off",outV()); check(standTestPct==0 && outV()<0.9f,"lift did not stop test");
    tick(0.85f,0,40); standTestPct=25; standDrivePct=25; standCut=false; standTestStartMs=nowMs; tick(0.85f,0,5); throttleBypass=true; tick(0.85f,0,2); check(standTestPct==0,"bypass did not stop test"); throttleBypass=false; tick(0.85f,0,40);
    { wheelieGovEnabled=false; standTestPct=25; standDrivePct=25; standCut=false; standTestStartMs=nowMs; tick(0.85f,0,5);   // gov OFF: only the stand check can stop it
      for(int k=0;k<15;k++){ nowMs+=10; standBeatMs=nowMs; dacLastOkMs=nowMs; simThrottleV=0.85f; readThrottleAndDriveDAC(0); }   // frame angle frozen 150 ms
      printf("   frame-sensor angle stops updating: test %s, out %.2f V\n",standTestPct?"STILL ON":"off",outV()); check(standTestPct==0 && outV()<0.9f,"stale frame angle did not stop test");
      wheelieGovEnabled=true; tick(0.85f,0,40); }
    standTestPct=0; standCut=true; tick(0.85f,0,40); wheelieGovEnabled=false; }
  printf("19. Frame-sensor data crosstalk on the grip wire (bench 2026-12-04: rest 0.90 V, spikes to 1.64 V)\n");
  { wheelieGovEnabled=false; tick(0.90f,0,40);
    int bad=0; simSpikeV=1.64f; simSpikeN=2; for(int i=0;i<300;i++){ tick(0.90f,0,1); if(outV()>0.9f) bad++; }
    printf("   2 of 5 samples spiked on EVERY run for 3 s: %d runs gave power\n",bad); check(bad==0,"partial-sample spikes reached the controller");
    bad=0; for(int i=0;i<50;i++){ simSpikeN=5; tick(0.90f,0,1); if(outV()>0.9f) bad++; simSpikeN=0; tick(0.90f,0,3); if(outV()>0.9f) bad++; }
    printf("   whole run spiked (all 5 samples), isolated, 50 times: %d runs gave power\n",bad); check(bad==0,"one fully-spiked run reached the controller");
    simSpikeN=5; tick(0.90f,0,2); float two=outV(); simSpikeN=0; tick(0.90f,0,5);
    printf("   two fully-spiked runs in a row: %.2f V (passes: the filter's limit, 20 ms of real signal)\n",two);
    tick(0.90f,0,1); bad=0; tick(0.98f,0,50); printf("   rest crept to 0.98 V: out %.2f V (deadband now to 1.00 V)\n",outV()); check(outV()<0.9f,"0.98 V rest gave power");
    tick(0.90f,0,40); int ms=0; while(outV()<3.5f && ms<200){ tick(4.2f,0,1); ms+=10; }
    printf("   real full twist: %d ms to full power (one extra 10 ms run for the two-run rule)\n",ms); check(ms<=30,"twist response too slow");
    tick(4.2f,0,20); tick(0.85f,0,1); printf("   release: %.2f V after one run (drops at once)\n",outV()); check(outV()<0.9f,"release not immediate");
    simSpikeN=0; tick(0.90f,0,40); }
  printf("21. RIDER POWER CAP (RIDERS page): the dash's output is scaled to the rider's max power and never above it\n");
  { wheelieGovEnabled=false; govMode=GOV_MODE_LIMIT; const float st=1.15f, span=3.85f-1.15f;
    riderPowerPct=100; tick(0.85f,0,40); tick(2.6f,0,5); float mid100=outV(); tick(4.2f,0,5); float full100=outV();
    riderPowerPct=60;  tick(0.85f,0,40); tick(2.6f,0,5); float mid60=outV();  tick(4.2f,0,5); float full60=outV();
    float cap60=st+0.6f*span;
    printf("   full twist: 100%% -> %.2f V, 60%% -> %.2f V (cap %.2f V)\n",full100,full60,cap60);
    check(full60<=cap60+0.01f && full60>=cap60-0.05f,"60% rider: full twist not at the cap");
    printf("   part twist: 100%% -> %.2f V, 60%% -> %.2f V (scaled: whole grip range still used)\n",mid100,mid60);
    check(fabsf((mid60-st)-0.6f*(mid100-st))<0.05f,"60% rider: part twist not scaled");
    int over=0; std::mt19937 rr(3); std::uniform_real_distribution<float> UU(0,1);
    govMode=GOV_MODE_HOLD; holdTargetDeg=12; targetPitchCut=17; wheelieGovEnabled=true; tick(0.85f,0,40);
    for(int i=0;i<3000;i++){ tick(4.3f,25*UU(rr),1); if(relay && outV()>cap60+0.01f) over++; }
    printf("   HOLD 12/17, throttle pinned, random angles, 30 s: %d runs above the cap\n",over); check(over==0,"HOLD went above the rider's cap");
    govMode=GOV_MODE_LIMIT; wheelieGovEnabled=false;
    tick(0.85f,0,40); standTestPct=100; standDrivePct=100; standTestStartMs=nowMs; standCut=true; tick(0.85f,0,5); standCut=false; tick(0.85f,0,20); float stand=outV();   // armed, then spin (as the sequencer does)
    standTestPct=0; standDrivePct=0; standCut=true; tick(0.85f,0,40);
    printf("   stand test asking 100%%: %.2f V (cap %.2f V)\n",stand,cap60);
    check(stand>0.9f,"stand test did not run (check is meaningless)"); check(stand<=cap60+0.01f,"stand test went above the rider's cap");
    riderPowerPct=0; tick(0.85f,0,40); tick(4.2f,0,5); float floor0=outV();
    printf("   corrupt cap 0%%: full twist %.2f V (treated as the 30%% minimum, %.2f V)\n",floor0,st+0.3f*span); check(fabsf(floor0-(st+0.3f*span))<0.05f,"cap below the minimum not clamped");
    riderPowerPct=100; tick(0.85f,0,40); }
  printf("22. HOLD SPEED LIMIT (HOLD 12/17, limit 9 mph): pop at 4.5 mph, throttle pinned\n");
  { // same plant as 15 + road speed: accel = 15 mph/s x power (holding ~0.4 power = ~6 mph/s, ride 71), speed sent every 200 ms
    struct Case{const char* n; float A,tau,bal,G;} cs[]={{"nominal",1300,0.15f,80,1000},{"strong motor",1700,0.15f,80,1000},{"weak motor",1050,0.15f,80,1000},{"slow controller",1300,0.30f,80,1000},{"heavier front",1300,0.15f,80,1150},{"balance pt 60",1300,0.15f,60,1000},{"ride 71 fit",1403,0.11f,32.7f,1903}};
    // mode 0: speed OK, 1: no speed at all, 2: speed stops arriving 0.5 s into the hold, 3: limit OFF, 4: pop at 11 mph (already over),
    // 5: limit OFF, the rider lets go at 9 mph instead (what ride 71 did) - the landing to compare against. maxFall = touchdown rate.
    auto run=[&](const Case& c, int mode, bool gyro, float& peak, float& trigMph, float& landT, float& maxFall, float& relift, float& endMph, float& heldS){
      govMode=GOV_MODE_HOLD; holdTargetDeg=12; targetPitchCut=17; wheelieGovEnabled=true; holdMaxMph=(mode==3)?0:9; simGyroOn=false; simGyroNoise=0;
      holdMphNow=NAN; holdMphMs=0; tick(0.85f,0,60); simGyroOn=gyro; simGyroNoise=gyro?15.0f:0.0f;
      float th=0,w=0,ul=0,mph=(mode==4)?11.0f:4.5f; peak=0; trigMph=-1; landT=-1; maxFall=0; relift=0; endMph=0; heldS=0;
      uint32_t t0=nowMs, trigAt=0, lastSend=0; bool wasUp=false, let=false; float thr=4.3f;
      for(int k=0;k<800;k++){
        if(mode!=1 && !(mode==2 && nowMs-t0>800) && nowMs-lastSend>=200){ lastSend=nowMs; holdMphNow=mph; holdMphMs=nowMs; }
        if(mode==1) holdMphNow=NAN;
        if(mode==5 && !let && holdActive && mph>=9.0f){ let=true; thr=0.85f; }
        simGyroDps=w; tick(thr,th,1); float v=outV(); float u=v<1.16f?0:(v-1.15f)/(3.85f-1.15f); ul+=(u-ul)*(0.01f/c.tau);
        float a=c.A*ul - c.G*sinf((c.bal-th)*3.14159f/180); if(th<=0&&a<0){a=0;w=0;} w+=a*0.01f; th+=w*0.01f; float wPre=w; if(th<0){th=0;w=0;}
        mph += (fminf(12.0f*ul, 7.0f) - 0.3f)*0.01f; if(mph<0) mph=0;   // ride 71: ~6-7 mph/s at full power or while held
        if(holdActive && th>8) heldS+=0.01f;
        if(th>peak && !trigAt) peak=th;
        if((holdLetDown || let) && !trigAt){ trigAt=nowMs; trigMph=mph; }
        if(trigAt){ if(th>2) wasUp=true; if(landT<0 && wasUp && th<0.3f){ landT=(nowMs-trigAt)/1000.0f; maxFall=wPre; } if(landT>=0 && th>relift) relift=th; }
      }
      endMph=mph; simGyroOn=false; simGyroNoise=0; };
    // (let-down gains 8 deg/s / 0.05 picked 2026-12-05 from a grid of 4-8 deg/s x 0-0.08: ride 71 bike touchdown ~22-43 deg/s vs ~143 letting go)
    printf("   speed OK:           first peak  let-down at   lands after  touchdown (let go)  re-lift after  speed after 8 s\n");
    for(int g=0; g<2; g++) for(auto&c:cs){ float pk,tm,lt,mf,rl,em,hs; float rpk,rtm,rlt,rmf,rrl,rem,rhs; run(c,5,g,rpk,rtm,rlt,rmf,rrl,rem,rhs); run(c,0,g,pk,tm,lt,mf,rl,em,hs);
      printf("   %-14s%-5s %8.1f %10.1f mph %9.2f s %6.0f (%4.0f) deg/s %8.1f deg %11.1f mph\n",c.n,g?"+gyro":"",pk,tm,lt,mf,rmf,rl,em);
      check(pk<22.0f,"soft launch: first peak past the ceiling");
      check(tm>0 && tm<11.5f,"let-down did not start by 11.5 mph (9 mph limit + one 200 ms speed sample at 7 mph/s + filter)");
      check(lt>0 && lt<2.5f,"let-down did not land within 2.5 s");
      if(g) check(mf>=0.7f*rmf,"gyro rate: let-down not clearly (30%) softer than letting go at the same moment");
      else  check(mf>=0.9f*rmf,"angle rate (no gyro): let-down not softer than letting go");
      if(!strcmp(c.n,"ride 71 fit")) check(mf>-45.0f,"ride 71 bike: let-down touched down at over 45 deg/s");
      check(rl<3.0f,"front lifted again after the let-down with the throttle still pinned"); }
    { float pk,tm,lt,mf,rl,em,hs; const Case& c=cs[0];
      run(c,1,true,pk,tm,lt,mf,rl,em,hs); printf("   no speed at all:     let-down %s, lands %.2f s later, held %.1f s\n", lt>0?"yes":"NO", lt, hs);
      check(lt>0 && hs<1.8f,"no speed: held too long / never let down");
      run(c,2,true,pk,tm,lt,mf,rl,em,hs); printf("   speed lost mid-hold: let-down %s, lands %.2f s later, held %.1f s\n", lt>0?"yes":"NO", lt, hs);
      check(lt>0 && hs<2.5f,"speed lost: never let down");
      run(c,3,true,pk,tm,lt,mf,rl,em,hs); printf("   limit OFF:           let-down %s, held %.1f s, %.1f mph after 8 s\n", tm>0?"YES (wrong)":"no", hs, em);
      check(tm<0 && hs>5.0f,"limit OFF: the hold did not keep going");
      run(c,4,true,pk,tm,lt,mf,rl,em,hs); printf("   pop at 11 mph:       first peak %.1f, let-down at %.1f mph, lands %.2f s later, re-lift %.1f\n", pk, tm, lt, rl);
      check(pk<14.0f && lt>0 && rl<8.0f,"pop over the limit: not let down at once"); }
    { // roll off after a let-down, twist again: a new pop must be allowed (latch clears on roll-off)
      float pk,tm,lt,mf,rl,em,hs; run(cs[0],0,true,pk,tm,lt,mf,rl,em,hs); bool latchedOk=true;
      tick(0.85f,0,30); holdMphNow=4.0f; holdMphMs=nowMs; tick(4.3f,0,10); for(int i=0;i<20;i++) tick(4.3f,8.0f+i*0.2f,1);
      printf("   roll off, twist again at 4 mph: HOLD %s\n", holdActive?"engages (new pop allowed)":"BLOCKED");
      check(holdActive,"latch did not clear on roll-off"); (void)latchedOk; }
    { // flat road above the limit, throttle pinned, no wheelie: a 3.5 deg bump must not cut power for long
      govMode=GOV_MODE_HOLD; holdMaxMph=9; wheelieGovEnabled=true; tick(0.85f,0,40); int idle=0;
      for(int i=0;i<300;i++){ holdMphNow=14.0f; holdMphMs=nowMs; float p=(i>=100&&i<130)?3.5f:0.0f; tick(4.3f,p,1); if(i>140 && outV()<1.0f) idle++; }
      printf("   14 mph on the flat, 3.5 deg bump, throttle pinned: idle %d ms after the bump\n", idle*10);
      check(idle==0,"bump at speed in HOLD mode left the power cut"); }
    holdMaxMph=0; holdMphNow=NAN; govMode=GOV_MODE_LIMIT; wheelieGovEnabled=true; targetPitchCut=25; }
  printf("7. Random torture: 200k steps, output must never exceed the rider's own request\n");
  std::mt19937 r(7); std::uniform_real_distribution<float> U(0,1); int viol=0, stockSteps=0;
  int capViol=0;
  for(int i=0;i<200000;i++){ if(i%997==0) riderPowerPct=(uint8_t)(U(r)<0.3f?100:30+70*U(r)); wheelieGovEnabled=U(r)<0.7f; float th=U(r)<0.05f?5.0f*U(r)+0.0f: 0.85f+3.4f*U(r); float p=-10+60*U(r);
    nowMs+=10; if(U(r)>0.01f) imuBeatMs=nowMs; if(U(r)>0.01f) dacLastOkMs=nowMs; if(U(r)<0.002f) guardLatch=true; simThrottleV=th;
    readThrottleAndDriveDAC(p); float req=lastReqV; float o=outV();
    if(!relay){ stockSteps++; continue; }          // relay off = stock path: governor physically bypassed (architecture limit)
    if(o>req+0.01f) viol++;
    if(o>1.15f+fmaxf(riderPowerPct,30)/100.0f*(3.85f-1.15f)+0.01f) capViol++;
    if(wheelieGovEnabled && p>=26 && o>0.9f) viol++; }
  riderPowerPct=100; check(capViol==0,"random test: output above the rider's power cap"); printf("   above the rider's power cap (random caps 30-100%%): %d\n",capViol);
  check(viol==0,"random test violations"); printf("   violations while relay on: %d\n   steps on the STOCK path (DAC dead, governor bypassed): %d of 200000\n",viol,stockSteps);
  printf("\n%s\n", fails? "SOME CHECKS FAILED":"ALL CHECKS PASSED");
}
