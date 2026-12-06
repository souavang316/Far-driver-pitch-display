#include <string>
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
#define GOV_CEILING_DEG 30.0f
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
#define LIFT_REQ 0.60f           // LIFT (keep in step with main.cpp)
#define LIFT_START_DEG 1.0f
#define LIFT_MAX_DPS 25.0f
#define LIFT_K 3.0f
#define LIFT_MIN_DPS 6.0f
#define LIFT_KR 0.020f
#define LIFT_KI 0.010f
#define LIFT_BASE 0.60f
#define LIFT_ARM_DPS 5.0f
#define LIFT_HANDOVER_DEG 1.0f
#define LIFT_DOWN_DPS 15.0f
#define BRAKE_RETURN_S 1.0f
static bool simBrake=false; static inline bool ctrlBrake(){ return simBrake; }
static bool liftOn=false; static volatile bool liftClimbing=false; static volatile bool liftActive=false;
#define GOV_RATE_TAU_S 0.05f
#define GOV_GYRO_TAU_S 0.02f
#define GOV_TRIM_ZONE_DEG 5.0f
#define GOV_LEAD_FREE_DPS 20.0f
#define GOV_RETURN_S 0.5f
#define GOV_LEAD_MIN_DEG 4.0f
#define GOV_ZONE_FLOOR_DEG 8.0f
float govRateDps=0; static float govPredicted=0; volatile bool govRateFromGyro=false;
// gyro pitch rate (SH-2 mode, proven): off = the governor differences the angle, as before
static bool simGyroOn=false; static float simGyroDps=0, simGyroNoise=0, simGyroBias=0; static unsigned gyroSeed=1;
static bool govGyroRate(float& d){ if(!simGyroOn) return false; gyroSeed=gyroSeed*1103515245u+12345u; float u=((gyroSeed>>8)&0xFFFF)/32767.5f-1.0f; d=simGyroDps+simGyroBias+simGyroNoise*u; return true; }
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
  printf("15. WHEELIE HOLD on a simulated bike (target 12, cutoff 25 under the 30 deg ceiling; was 17/22)\n");
  { // plant: alpha = A*u_lagged - G*sin(balance - angle); controller lag tau
    // plant fitted to ride_0007: front falls back at ~430 deg/s^2 from 55 deg, rises 150-200 deg/s^2 on full power
    struct Case{const char* n; float A,tau,bal,G;} cs[]={{"nominal",1300,0.15f,80,1000},{"strong motor",1700,0.15f,80,1000},{"weak motor",1050,0.15f,80,1000},{"slow controller",1300,0.30f,80,1000},{"heavier front",1300,0.15f,80,1150},{"balance pt 60",1300,0.15f,60,1000}};
    for(auto&c:cs){ govMode=GOV_MODE_HOLD; holdTargetDeg=12; targetPitchCut=25; wheelieGovEnabled=true; tick(0.85f,0,60);
      float th=0,w=0,ul=0,G=c.G; float peak=0,minAfter=99,sum=0,sum2=0; int n=0; bool landed=false;
      for(int k=0;k<600;k++){ tick(4.3f,th,1); float v=outV(); float u=v<1.16f?0:(v-1.15f)/(3.85f-1.15f); ul+=(u-ul)*(0.01f/c.tau);
        float a=c.A*ul - G*sinf((c.bal-th)*3.14159f/180); if(th<=0&&a<0){a=0;w=0;} w+=a*0.01f; th+=w*0.01f; if(th<0){th=0;w=0;}
        if(th>peak) peak=th; if(k>200){ if(th<minAfter)minAfter=th; sum+=th; sum2+=th*th; n++; if(th<1) landed=true; } }
      float mean=sum/n, sd=sqrtf(fmaxf(0,sum2/n-mean*mean));
      printf("   %-18s peak %5.1f  then holds %5.1f +/- %4.1f deg (min %5.1f)%s\n",c.n,peak,mean,sd,minAfter,landed?"  LANDED":""); check(peak<30.0f,"hold went well past cutoff (more than 5 deg)"); }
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
    struct Case{const char* n; float A,tau,bal,G;} cs[]={{"nominal",1300,0.15f,80,1000},{"strong motor",1700,0.15f,80,1000},{"weak motor",1050,0.15f,80,1000},{"slow controller",1300,0.30f,80,1000},{"heavier front",1300,0.15f,80,1150},{"balance pt 60",1300,0.15f,60,1000}};
    printf("   WHEELIE HOLD (target 12, cutoff 25) with the gyro rate (+15 deg/s noise):\n");
    for(auto&c:cs){ govMode=GOV_MODE_HOLD; holdTargetDeg=12; targetPitchCut=25; wheelieGovEnabled=true; simGyroOn=false; tick(0.85f,0,60);
      simGyroOn=true; simGyroNoise=15.0f;
      float th=0,w=0,ul=0,G=c.G; float peak=0,minAfter=99,sum=0,sum2=0; int n=0; bool landed=false;
      for(int k=0;k<600;k++){ simGyroDps=w; tick(4.3f,th,1); float v=outV(); float u=v<1.16f?0:(v-1.15f)/(3.85f-1.15f); ul+=(u-ul)*(0.01f/c.tau);
        float a=c.A*ul - G*sinf((c.bal-th)*3.14159f/180); if(th<=0&&a<0){a=0;w=0;} w+=a*0.01f; th+=w*0.01f; if(th<0){th=0;w=0;}
        if(th>peak) peak=th; if(k>200){ if(th<minAfter)minAfter=th; sum+=th; sum2+=th*th; n++; if(th<1) landed=true; } }
      float mean=sum/n, sd=sqrtf(fmaxf(0,sum2/n-mean*mean));
      printf("   %-18s peak %5.1f  then holds %5.1f +/- %4.1f deg (min %5.1f)%s\n",c.n,peak,mean,sd,minAfter,landed?"  LANDED":""); check(peak<30.0f,"gyro: hold went well past cutoff (more than 5 deg)"); }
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
    govMode=GOV_MODE_HOLD; holdTargetDeg=12; targetPitchCut=25; wheelieGovEnabled=true; tick(0.85f,0,40);
    for(int i=0;i<3000;i++){ tick(4.3f,25*UU(rr),1); if(relay && outV()>cap60+0.01f) over++; }
    printf("   HOLD 12/25, throttle pinned, random angles, 30 s: %d runs above the cap\n",over); check(over==0,"HOLD went above the rider's cap");
    govMode=GOV_MODE_LIMIT; wheelieGovEnabled=false;
    tick(0.85f,0,40); standTestPct=100; standDrivePct=100; standTestStartMs=nowMs; standCut=true; tick(0.85f,0,5); standCut=false; tick(0.85f,0,20); float stand=outV();   // armed, then spin (as the sequencer does)
    standTestPct=0; standDrivePct=0; standCut=true; tick(0.85f,0,40);
    printf("   stand test asking 100%%: %.2f V (cap %.2f V)\n",stand,cap60);
    check(stand>0.9f,"stand test did not run (check is meaningless)"); check(stand<=cap60+0.01f,"stand test went above the rider's cap");
    riderPowerPct=0; tick(0.85f,0,40); tick(4.2f,0,5); float floor0=outV();
    printf("   corrupt cap 0%%: full twist %.2f V (treated as the 30%% minimum, %.2f V)\n",floor0,st+0.3f*span); check(fabsf(floor0-(st+0.3f*span))<0.05f,"cap below the minimum not clamped");
    riderPowerPct=100; tick(0.85f,0,40); }
  printf("22. LIFT (HOLD mode): full twist from rolling, the dash meters the climb to the HOLD angle (bike fitted to ride 71 + variants)\n");
  { struct Case{const char* n; float A,tau,bal,G;} cs[]={{"ride71 fit",1403,0.11f,32.7f,1903},{"motor -20%",1122,0.11f,32.7f,1903},{"motor +20%",1684,0.11f,32.7f,1903},{"lag 0.20s",1403,0.20f,32.7f,1903},{"bal 28",1403,0.11f,28,1903},{"bal 38",1403,0.11f,38,1903}};
    float climbPeak=0; std::vector<float> trV, trTh;
    auto run=[&](const Case& c, bool lift, float tgt, float thrV, float& peak, float& maxRise, float& sd, int& flips){
      liftOn=lift; govMode=GOV_MODE_HOLD; holdTargetDeg=tgt; targetPitchCut=20; wheelieGovEnabled=true; simGyroOn=false; tick(0.85f,0,60);
      simGyroOn=true; simGyroNoise=15.0f; gyroSeed=1; float th=0,w=0,ul=0; peak=0; maxRise=0; flips=0; float s1=0,s2=0; int n=0;
      trV.clear(); trTh.clear();
      for(int k=0;k<400;k++){ simGyroDps=w; tick(thrV,th,1); float v=outV(); trV.push_back(v); trTh.push_back(th); float u=v<1.16f?0:(v-1.15f)/(3.85f-1.15f); ul+=(u-ul)*(0.01f/c.tau);
        float a=c.A*ul - c.G*sinf((c.bal-th)*3.14159f/180); if(th<=0&&a<0){a=0;w=0;} w+=a*0.01f; th+=w*0.01f; if(th<0){th=0;w=0;}
        if(th>60){ flips=1; break; } if(th>peak) peak=th; if(k<120) climbPeak=peak; if(w>maxRise) maxRise=w; if(k>=200){ s1+=th; s2+=th*th; n++; } }
      sd=n?sqrtf(fmaxf(0,s2/n-(s1/n)*(s1/n))):0; simGyroOn=false; simGyroNoise=0; liftOn=false; };
    for(float tgt: {8.0f,12.0f,15.0f}){ printf("   target %.0f, cutoff 20:   HOLD today: peak / max rise      LIFT: peak / max rise / hold +/-\n",tgt);
      for(auto&c:cs){ float p0,r0,s0,p1,r1,s1; int f0,f1; run(c,false,tgt,4.3f,p0,r0,s0,f0); run(c,true,tgt,4.3f,p1,r1,s1,f1); float cp=climbPeak;
        bool slow=c.tau>0.15f;
        printf("   %-11s %14s %5.0f deg/s  %13s %5.0f deg/s %5.1f   climb peak %4.1f%s\n",c.n,f0?"FLIPS":(std::to_string((int)lroundf(p0))+" deg").c_str(),r0,f1?"FLIPS":(std::to_string((int)lroundf(p1))+" deg").c_str(),r1,s1,cp,
               (f1&&slow)?"  (HOLD balance with a slow controller - flips without LIFT too)":"");
        check(cp<=tgt+8.0f,"LIFT: climb overshot the target by more than 8 deg"); check(cp<GOV_CEILING_DEG,"LIFT: climb reached the ceiling");
        if(!slow){ check(!f1,"LIFT: the bike flipped over"); check(r1<=60.0f,"LIFT: climb faster than 60 deg/s"); } } }
    // part throttle: LIFT must not act (rides exactly like HOLD without LIFT)
    { // under LIFT_REQ LIFT must not start a climb: identical to HOLD until HOLD's own engage angle (3 deg at target 12);
      // from there (gyro rate) LIFT's rate loop holds instead of the HOLD PID - by design
      float p0,r0,s0,p1,r1,s1; int f0,f1; Case strong={"motor +50%",2105,0.11f,32.7f,1903};
      run(strong,false,12,2.9f,p0,r0,s0,f0); auto v0=trV, t0=trTh; run(strong,true,12,2.9f,p1,r1,s1,f1);
      check(p0>3.0f,"part-twist case never lifted the front (check would be meaningless)");
      int same=1; for(size_t i=0;i<v0.size()&&i<trV.size()&&t0[i]<3.0f;i++) if(fabsf(v0[i]-trV[i])>0.001f||fabsf(t0[i]-trTh[i])>0.001f) same=0;
      printf("   part twist (2.9 V = 59%%, under LIFT_REQ, motor +50%% bike): same as HOLD up to 3 deg: %s; then held: without LIFT peak %.1f +/-%.1f, with LIFT peak %.1f +/-%.1f%s\n",same?"yes":"NO",p0,s0,p1,s1,f1?" FLIPS":"");
      check(same,"LIFT acted below LIFT_REQ before HOLD's engage angle"); check(!f1,"LIFT flipped at part twist"); }
    { // gyro rate: LIFT's rate loop keeps the hold; no gyro rate: the HOLD PID takes over near the target
      for(int g=1; g>=0; g--){ liftOn=true; govMode=GOV_MODE_HOLD; holdTargetDeg=12; targetPitchCut=20; wheelieGovEnabled=true; simGyroOn=false; tick(0.85f,0,60);
        simGyroOn=g; simGyroNoise=0; simGyroDps=8; float a3=0; tick(4.3f,0,3); for(int i=0;i<200&&a3<12.0f;i++){ a3+=0.08f; tick(4.3f,a3,1); }
        simGyroDps=0; tick(4.3f,12.0f,30); bool lc=liftActive;
        printf("   at the target with %s: %s holds%s\n",g?"the gyro rate":"NO gyro rate",lc?"LIFT's rate loop":"the HOLD PID",holdActive?"":" (NOT HOLDING)");
        check(holdActive,"not holding at the target"); check(g?lc:!lc, g?"gyro rate: LIFT's rate loop should hold":"no gyro rate: the HOLD PID should hold");
        simGyroOn=false; liftOn=false; tick(0.85f,0,60); } }
    // roll-off mid-climb: control straight back to the rider (idle)
    { liftOn=true; govMode=GOV_MODE_HOLD; holdTargetDeg=12; targetPitchCut=20; wheelieGovEnabled=true; tick(0.85f,0,60);
      tick(4.3f,0,5); for(int i=0;i<6;i++) tick(4.3f,1.0f+i,1); bool climbing=liftClimbing; tick(0.85f,7,2);
      printf("   climbing at 6 deg: %s; rider rolls off -> out %.2f V, climb %s\n",climbing?"yes":"NO",outV(),liftClimbing?"STILL ON":"off");
      check(climbing,"LIFT did not take over at the start of the climb"); check(outV()<0.9f && !liftClimbing,"roll-off did not hand control back"); liftOn=false; }
    govMode=GOV_MODE_LIMIT; wheelieGovEnabled=true; targetPitchCut=25; }
  printf("23. LIFT edge cases: targets, sensor faults, rider habits, capped riders, ground false triggers (vs HOLD without LIFT)\n");
  { struct Bk{ float A,tau,bal,G; };
    struct Opt{ float tgt=12, cut=20; bool gyro=true; float gNoise=15, gBias=0; int delayTicks=0; float aNoise=0; int gyroLossAt=-1, freezeAt=-1;
                float thr=4.3f; int brakeAt=-1, brakeLen=40, brakeLag=20; int ease=-1; float easeV=3.3f; int rollAt=-1, retwistAt=-1; bool dither=false; uint8_t cap=100; float slope=0; int steps=600; };
    struct Res{ float peak=0, maxRise=0, sd=0, minOut=9, avgEnd=0, outAtFreeze=9; int flips=0, overHand=0, overCap=0, climbTicks=0; float liftAt=99, outAfterBrake=0, peakAfterBrake=0, thAtBrake=0; };
    auto sim=[&](const Bk& b, bool lift, const Opt& o)->Res{ Res R;
      liftOn=lift; govMode=GOV_MODE_HOLD; holdTargetDeg=o.tgt; targetPitchCut=o.cut; wheelieGovEnabled=true; riderPowerPct=100; simGyroOn=false; simGyroBias=0; tick(0.85f,o.slope,60);
      riderPowerPct=o.cap; simGyroOn=o.gyro; simGyroNoise=o.gNoise; simGyroBias=o.gBias; gyroSeed=1;
      std::mt19937 nr(3); std::uniform_real_distribution<float> N(-1,1);
      float th=0,w=0,ul=0; float hist[64]={0}; float s1=0,s2=0; int n=0; float capV=1.15f+fmaxf(o.cap,30)/100.0f*(3.85f-1.15f);
      for(int k=0;k<o.steps;k++){
        hist[k%64]=th; float seen=hist[(k-o.delayTicks+64*4)%64]; if(k<o.delayTicks) seen=0; seen+=o.slope+o.aNoise*N(nr);
        if(k==o.gyroLossAt) simGyroOn=false;
        float tv=o.thr; if(o.ease>=0&&k>=o.ease) tv=o.easeV; if(o.dither) tv=(k/7)%2?4.05f:3.80f;
        if(o.rollAt>=0&&k>=o.rollAt&&(o.retwistAt<0||k<o.retwistAt)) tv=0.85f;
        bool plantBrk=o.brakeAt>=0&&k>=o.brakeAt&&k<o.brakeAt+o.brakeLen; simBrake=o.brakeAt>=0&&k>=o.brakeAt+o.brakeLag&&k<o.brakeAt+o.brakeLen+o.brakeLag; if(k==o.brakeAt) R.thAtBrake=th;
        simGyroDps=w; nowMs+=10; standBeatMs=nowMs; if(o.freezeAt<0||k<o.freezeAt) imuBeatMs=nowMs; dacLastOkMs=nowMs; simThrottleV=tv; simSampleI=0; readThrottleAndDriveDAC(seen);
        float v=outV(); if(v>lastReqV+0.01f) R.overHand++; if(v>capV+0.01f) R.overCap++; if(liftClimbing){ R.climbTicks++; if(R.liftAt>90) R.liftAt=seen; }
        if(o.freezeAt>=0&&k==o.freezeAt+15) R.outAtFreeze=v;
        float u=v<1.16f?0:(v-1.15f)/(3.85f-1.15f); if(plantBrk) u=0;                   // brake switch: the controller cuts the motor
        ul+=(u-ul)*(0.01f/b.tau);
        if(o.brakeAt>=0&&k>=o.brakeAt+o.brakeLen&&k<o.brakeAt+o.brakeLen+25&&v>R.outAfterBrake) R.outAfterBrake=v;   // first 0.25 s after release
        if(o.brakeAt>=0&&k>=o.brakeAt+o.brakeLen&&th>R.peakAfterBrake) R.peakAfterBrake=th;
        float a=b.A*ul-b.G*sinf((b.bal-th)*3.14159f/180); if(plantBrk&&th>0) a-=400;   // rear brake pulls the front down
        if(th<=0&&a<0){a=0;w=0;} w+=a*0.01f; th+=w*0.01f; if(th<0){th=0;w=0;}
        if(th>60){R.flips=1;break;} if(th>R.peak)R.peak=th; if(w>R.maxRise)R.maxRise=w; if(k>20&&v<R.minOut)R.minOut=v;
        if(k>=o.steps-200){s1+=th;s2+=th*th;n++;R.avgEnd+=th;} }
      R.sd=n?sqrtf(fmaxf(0,s2/n-(s1/n)*(s1/n))):0; R.avgEnd=n?R.avgEnd/n:0;
      simGyroOn=false; simGyroNoise=0; simGyroBias=0; simBrake=false; liftOn=false; riderPowerPct=100; nowMs+=10; imuBeatMs=nowMs; tick(0.85f,0,60); return R; };
    Bk fit={1403,0.11f,32.7f,1903};
    auto row=[&](const char* name, const Bk& b, const Opt& o, bool mustNotFlip){
      Res h=sim(b,false,o), l=sim(b,true,o);
      printf("   %-34s HOLD: %6s peak %4.1f rise %3.0f | LIFT: %6s peak %4.1f rise %3.0f end %4.1f +/-%3.1f\n",name,h.flips?"FLIPS":"ok",h.peak,h.maxRise,l.flips?"FLIPS":"ok",l.peak,l.maxRise,l.avgEnd,l.sd);
      check(l.overHand==0,"LIFT gave more than the hand asked"); check(l.overCap==0,"LIFT went over the rider's power cap");
      if(mustNotFlip && l.flips){ char m[96]; snprintf(m,sizeof m,"LIFT flipped: %s",name); check(false,m); }
      if(l.flips && !h.flips){ char m[96]; snprintf(m,sizeof m,"LIFT flipped where HOLD alone did not: %s",name); check(false,m); }
      return l; };
    printf("   -- targets (ride-71 bike) --\n");
    for(float c2: {20.0f,25.0f}) for(float t: {5.0f,8.0f,12.0f,15.0f,17.0f}){ if(t>c2-3) continue; Opt o; o.tgt=t; o.cut=c2; char nm[48]; snprintf(nm,sizeof nm,"target %.0f cutoff %.0f",t,c2);
      Res l=row(nm,fit,o,true); check(l.peak<GOV_CEILING_DEG,"LIFT: front reached the 30 deg ceiling"); }
    printf("   -- bikes / riders (target 8 and 12) --\n");
    struct NB{const char* n; Bk b;} bikes[]={{"heavy rider (motor -40%)",{842,0.11f,32.7f,1903}},{"strong motor +50%",{2105,0.11f,32.7f,1903}},{"low balance 24 deg",{1403,0.11f,24,1903}},
      {"high balance 42 deg",{1403,0.11f,42,1903}},{"light front (G -30%)",{1403,0.11f,32.7f,1332}},{"lag 0.15 s",{1403,0.15f,32.7f,1903}}};
    for(auto& nb: bikes) for(float t: {8.0f,12.0f}){ Opt o; o.tgt=t; char nm[64]; snprintf(nm,sizeof nm,"%s, target %.0f",nb.n,t); row(nm,nb.b,o,true); }
    printf("   -- sensor trouble (ride-71 bike, target 8 / 12) --\n");
    for(float t: {8.0f,12.0f}){ char nm[64]; Opt o; o.tgt=t;
      o.gyro=false; snprintf(nm,sizeof nm,"no gyro (angle rate), t%.0f",t); row(nm,fit,o,true); o=Opt(); o.tgt=t;
      o.gNoise=40; snprintf(nm,sizeof nm,"gyro noise 40 deg/s, t%.0f",t); row(nm,fit,o,true); o=Opt(); o.tgt=t;
      o.gBias=8; snprintf(nm,sizeof nm,"gyro bias +8 deg/s, t%.0f",t); row(nm,fit,o,true); o=Opt(); o.tgt=t;
      o.gBias=-8; snprintf(nm,sizeof nm,"gyro bias -8 deg/s, t%.0f",t); row(nm,fit,o,true); o=Opt(); o.tgt=t;
      o.delayTicks=5; snprintf(nm,sizeof nm,"angle 50 ms late, t%.0f",t); row(nm,fit,o,true); o=Opt(); o.tgt=t;
      o.aNoise=1.0f; snprintf(nm,sizeof nm,"angle noise +/-1 deg, t%.0f",t); row(nm,fit,o,true); o=Opt(); o.tgt=t;
      o.gyroLossAt=45; snprintf(nm,sizeof nm,"gyro lost mid-climb, t%.0f",t); row(nm,fit,o,true); }
    { Opt o; o.tgt=8; o.delayTicks=10; row("angle 100 ms late (report), t8",fit,o,false); }
    { Opt o; o.tgt=12; o.freezeAt=40; Res l=sim(fit,true,o);
      printf("   angle freezes mid-climb: 150 ms later out %.2f V (idle 0.85), %s\n",l.outAtFreeze,l.flips?"FLIPS":"no flip"); check(l.outAtFreeze<0.9f,"LIFT kept driving on a frozen angle"); }
    { // the cutoff must beat the climb: slow climb (base power learned up), then a sudden kick just under the handover
      liftOn=true; govMode=GOV_MODE_HOLD; holdTargetDeg=12; targetPitchCut=15; wheelieGovEnabled=true; riderPowerPct=100; tick(0.85f,0,60);
      simGyroOn=true; simGyroNoise=0; simGyroDps=8; float a2=0; tick(4.3f,0,3);
      for(int i=0;i<110&&a2<10.0f;i++){ a2+=0.08f; tick(4.3f,a2,1); } bool cl=liftClimbing;
      simGyroDps=35; for(int i=0;i<5;i++) tick(4.3f,10.5f+0.1f*i,1); float ov=outV();
      printf("   kick to 35 deg/s at 10.9 deg mid-climb (cutoff 15): climbing before %s, out %.2f V (must be idle)\n",cl?"yes":"NO",ov);
      check(cl,"kick test: the climb was not running"); check(ov<0.9f,"LIFT climb was not cut by the cutoff look-ahead");
      simGyroOn=false; simGyroDps=0; liftOn=false; tick(0.85f,0,60); }
    printf("   -- rider habits (ride-71 bike, target 12) --\n");
    { Opt o; o.dither=true; row("twist wobbling 80-90 % (LIFT edge)",fit,o,true); }
    { Opt o; o.ease=50; o.easeV=3.3f; row("eases to 72 % mid-climb",fit,o,true); }
    { Opt o; o.rollAt=50; o.retwistAt=70; row("rolls off mid-climb, re-twists 0.2 s",fit,o,true); }
    { Opt o; o.rollAt=50; o.retwistAt=58; row("blips off 80 ms mid-climb",fit,o,true); }
    { Opt o; o.steps=1500; Res l=row("holds full twist 15 s",fit,o,true); check(fabsf(l.avgEnd-12)<3.0f,"LIFT/HOLD drifted off the target in a long hold"); }
    printf("   -- brake lever mid-wheelie, throttle held (controller cuts the motor; the dash sees press and release 0.2 s late) --\n");
    for(int lift=1; lift>=0; lift--) for(float t: {8.0f,12.0f}) for(int len: {20,40,80}){ Opt o; o.tgt=t; o.brakeAt=200; o.brakeLen=len; o.steps=700;
      Res l=sim(fit,lift,o); char nm[80]; snprintf(nm,sizeof nm,"%s t%.0f, brake %.1f s",lift?"LIFT":"HOLD",t,len/100.0f);
      printf("   %-26s at %4.1f deg: first 0.25 s after release out max %.2f V (zero pull 1.15, full 3.85); peak after %4.1f%s; end %4.1f\n",nm,l.thAtBrake,l.outAfterBrake,l.peakAfterBrake,l.flips?" FLIPS":"",l.avgEnd);
      check(!l.flips,"flipped after a brake mid-wheelie"); check(l.overHand==0,"brake test: output above the hand");
      check(l.outAfterBrake<1.15f+0.15f*2.7f,"power surged back after the brake (more than 15 % in the first 0.25 s)");
      check(l.peakAfterBrake<20.0f,"front went past the cutoff after the brake");
      if(lift) check(l.peakAfterBrake<t+4.5f,"LIFT overshot more than 4.5 deg coming back after the brake (base power wound up?)"); }
    printf("   -- part twist 62-88 %% (LIFT arms at 60 %%; bikes that can lift at part throttle) --\n");
    { NB pb[]={{"strong motor +50%",{2105,0.11f,32.7f,1903}},{"light front (G -30%)",{1403,0.11f,32.7f,1332}},{"low balance 24 deg",{1403,0.11f,24,1903}},{"ride-71 bike",fit}};
      for(auto& nb: pb) for(float tv: {3.0f,3.4f,3.8f}) for(float t: {8.0f,12.0f}){ Opt o; o.tgt=t; o.thr=tv; char nm[64]; snprintf(nm,sizeof nm,"%s %.0f%% t%.0f",nb.n,100*(tv-1.0f)/3.2f,t); row(nm,nb.b,o,true); } }
    printf("   -- capped riders (full twist) --\n");
    for(uint8_t c3: {60,80}){ Opt o; o.tgt=8; o.cap=c3; char nm[48]; snprintf(nm,sizeof nm,"rider cap %u %%, target 8",(unsigned)c3); Res l=row(nm,fit,o,true);
      if(c3==80) check(l.climbTicks>0,"LIFT never armed for a capped rider at full twist"); }
    { Opt o; o.tgt=8; o.cap=50; Res l=row("rider cap 50 %, motor +50% bike, t8",Bk{2105,0.11f,32.7f,1903},o,true);
      check(l.peak>3.0f,"cap-50 test: the front never lifted (check meaningless)"); check(l.liftAt<3.0f,"LIFT did not arm (before HOLD's 3 deg) for a rider capped under LIFT_REQ at full twist"); printf("   (cap 50: LIFT took over at %.1f deg)\n",l.liftAt); }
    printf("   -- ground: full twist, front stays down (no lift possible: motor -70%%) --\n");
    { Bk weak={420,0.11f,32.7f,1903};
      for(float gn: {3.0f,15.0f}) for(float sl: {0.0f,2.0f,5.0f}){ Opt o; o.tgt=8; o.slope=sl; o.aNoise=1.5f; o.gNoise=gn; Res l=sim(weak,true,o), h=sim(weak,false,o);
        printf("   uphill %.0f deg, angle noise 1.5, gyro noise %2.0f: lowest output LIFT %.2f V / HOLD alone %.2f V (full 3.85)\n",sl,gn,l.minOut,h.minOut);
        check(l.overHand==0,"LIFT gave more than the hand on the ground");
        if(gn<5) check(l.minOut>=h.minOut-0.01f,"LIFT cut power on the ground where HOLD alone did not"); } }
    govMode=GOV_MODE_LIMIT; wheelieGovEnabled=true; targetPitchCut=25; riderPowerPct=100; }
  printf("7. Random torture: 200k steps, output must never exceed the rider's own request\n");
  std::mt19937 r(7); std::uniform_real_distribution<float> U(0,1); int viol=0, stockSteps=0;
  int capViol=0;
  for(int i=0;i<200000;i++){ if(i%997==0){ riderPowerPct=(uint8_t)(U(r)<0.3f?100:30+70*U(r)); govMode=U(r)<0.5f?GOV_MODE_HOLD:GOV_MODE_LIMIT; liftOn=U(r)<0.5f; simBrake=U(r)<0.2f; holdTargetDeg=5+15*U(r); targetPitchCut=fmaxf(holdTargetDeg+3,10+15*U(r)); } wheelieGovEnabled=U(r)<0.7f; float th=U(r)<0.05f?5.0f*U(r)+0.0f: 0.85f+3.4f*U(r); float p=-10+60*U(r);
    nowMs+=10; if(U(r)>0.01f) imuBeatMs=nowMs; if(U(r)>0.01f) dacLastOkMs=nowMs; if(U(r)<0.002f) guardLatch=true; simThrottleV=th;
    readThrottleAndDriveDAC(p); float req=lastReqV; float o=outV();
    if(!relay){ stockSteps++; continue; }          // relay off = stock path: governor physically bypassed (architecture limit)
    if(o>req+0.01f) viol++;
    if(o>1.15f+fmaxf(riderPowerPct,30)/100.0f*(3.85f-1.15f)+0.01f) capViol++;
    if(wheelieGovEnabled && p>=26 && o>0.9f) viol++; }
  simBrake=false; liftOn=false; govMode=GOV_MODE_LIMIT; targetPitchCut=25; riderPowerPct=100; check(capViol==0,"random test: output above the rider's power cap"); printf("   above the rider's power cap (random caps 30-100%%): %d\n",capViol);
  check(viol==0,"random test violations"); printf("   violations while relay on: %d\n   steps on the STOCK path (DAC dead, governor bypassed): %d of 200000\n",viol,stockSteps);
  printf("\n%s\n", fails? "SOME CHECKS FAILED":"ALL CHECKS PASSED");
}
