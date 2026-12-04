# Regenerates throttle.inc from the firmware source (run: python3 gen_includes.py path/to/main.cpp)
import sys
src=open(sys.argv[1] if len(sys.argv)>1 else '/root/spotter_35/src/main.cpp').read()
def grab(a,b):
    i=src.index(a); j=src.index(b,i); return src[i:j]
open('throttle.inc','w').write(grab("void readThrottleAndDriveDAC(float relativePitch) {","static void fdApplyBattery();"))
open('auto.inc','w').write(grab("#ifndef BRAKE_OUT_PIN","// ---- pop detection"))   # stand/ground/angle test sequencer
