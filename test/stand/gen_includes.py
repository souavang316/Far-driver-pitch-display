# Regenerates throttle.inc and extracted.inc from the firmware source (run: python3 gen_includes.py path/to/main.cpp)
import sys
src=open(sys.argv[1] if len(sys.argv)>1 else '/root/spotter_35/src/main.cpp').read()
def grab(a,b):
    i=src.index(a); j=src.index(b,i); return src[i:j]
open('throttle.inc','w').write(grab("void readThrottleAndDriveDAC(float relativePitch) {","static void fdApplyBattery();"))
open('extracted.inc','w').write("static float gyroBias[3];\n"+grab("void normalize(float v[3]) {","float calculateInstantPitch();")+"\n"+grab("#define PITCH_1D_SIGN","static float g0cal[3]")+"\n"+grab("float calculateInstantPitch() {","// ---------------- Gyro + accelerometer fusion")+"\n"+grab("// ---------------- Gyro + accelerometer fusion (v1.7)","static volatile bool imuPausedAck"))
