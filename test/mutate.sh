#!/bin/bash
# mutation check: each deliberately broken copy of the firmware MUST fail the bench
run() { name="$1"; shift; rm -rf /tmp/mut && cp -r /root/spotter_35/src /tmp/mut && python3 -c "$1" && \
  g++ -std=gnu++17 -O2 -I/tmp/mut -Ishim test.cpp -o /tmp/mut/t 2>/tmp/mut/err || { echo "$name: BUILD FAILED"; head -3 /tmp/mut/err; return; }
  r=$(timeout 600 /tmp/mut/t 300 120 2>&1 | tail -1); echo "$name -> $r"; }
M='import sys
p="/tmp/mut/fd_write.cpp"; s=open(p).read()
def r(a,b):
    global s
    assert a in s, a[:50]; s=s.replace(a,b,1)
'
run "M1 v17 bug (no by-hand check + base sync for all cards)" "$M
r('if (!fdTouched(i)) continue;','')
r('if (fdWritePlanned(i) && fdCtrlValue(i, c)) fdBase[i] = c; }\n    fdUntouchAll();','if (fdWritable(i) && fdCtrlValue(i, c)) fdBase[i] = c; }\n    fdUntouchAll();')
open(p,'w').write(s)"
run "M2 ignore wheel/throttle during the write" "$M
r('if (bad) { startRevert','if (0) { startRevert')
open(p,'w').write(s)"
run "M3 SAVE without waiting for confirmation" "$M
r('if (fdMemMs[j.addr] > tSent + 50 && fdMem[j.addr] == j.newW)','if (true)')
open(p,'w').write(s)"
run "M4 no 25% current limit" "$M
r('if (A->maxRel > 0 && ctrl > 0','if (0 && ctrl > 0')
open(p,'w').write(s)"
run "M5 no READ-first check" "$M
r('if (fabsf(fdBase[i] - ctrl) > fdParams[i].step * 0.5f + 1e-3f) { skipped++; why = \"TAP READ FIRST\"; continue; }','')
open(p,'w').write(s)"
run "M6 single SAVE tap writes (no confirm)" "$M
r('if (n) {\n        armUntil','if (n) { char q[80]; fdWriteCommit(stopped, released, q, sizeof(q));\n        armUntil')
open(p,'w').write(s)"
run "M7 re-plan allowed mid-write" "$M
r('if (stNow() != 0) { snprintf(m, sizeof(m), \"WRITE IN PROGRESS - WAIT\"); return m; }','')
r('if (stNow() != 0) { snprintf(msg, msgLen, \"WRITE IN PROGRESS\"); return 0; }','')
open(p,'w').write(s)"
