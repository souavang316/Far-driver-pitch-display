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
run "M8 regen: no 5 A per-save limit" "$M
r('if (A->maxAbs > 0 && fabsf(v - ctrl) > A->maxAbs + 1e-3f)','if (0)')
open(p,'w').write(s)"
run "M9 regen: Brake above Max Brake allowed in the plan" "$M
r('if (!regenPairOk(true)) {\n        for','if (0) {\n        for')
open(p,'w').write(s)"
run "M10 regen: no re-check at the 2nd tap (phone app lowered Max)" "$M
r('if (!regenPairOk(true)) { snprintf(msg, msgLen, \"CONTROLLER CHANGED','if (0) { snprintf(msg, msgLen, \"CONTROLLER CHANGED')
open(p,'w').write(s)"
run "M11 regen: no write ordering (Brake briefly above Max)" "$M
r('if ((maxFirst && kB < kM) || (!maxFirst && kM < kB))','if (0)')
open(p,'w').write(s)"
run "M12 undo in forward order (Brake briefly above Max while undoing)" "$M
r('int k = (revertUpTo < nJobs ? revertUpTo : nJobs) - 1 - cur;','int k = cur;')
open(p,'w').write(s)"
run "M13 SAVE button fires a plan made by the REGEN button" "$M
r('if (nJobs && !regenPlan && armUntil','if (nJobs && armUntil')
open(p,'w').write(s)"
run "M14 REGEN ON accepts a bad remembered mode (1 = off, junk)" "$M
r('regenMemMode = regenModeOk(mode) ? mode : 0xFF;','regenMemMode = mode;')
r('md1 = regenModeOk(regenMemMode) ? regenMemMode : REGEN_MODE_DEFAULT_ON;','md1 = regenMemMode != 0xFF ? regenMemMode : REGEN_MODE_DEFAULT_ON;')
open(p,'w').write(s)"
run "M15 REGEN OFF remembered even when the write failed" "$M
r('if (regenPlan && ok && (fdMem[REG_REGENMODE] & REGEN_MODE_MASK) == REGEN_MODE_OFF && regenModeOk(regenPendMode)) {','if (regenPlan) {')
r('nJobs = 0; memset(planned, 0, sizeof(planned)); st = W_IDLE; regenPlan = false; regenPendMode = 0xFF;','nJobs = 0; memset(planned, 0, sizeof(planned)); st = W_IDLE; regenMemNew = regenPlan; regenPlan = false; regenPendMode = 0xFF;')
open(p,'w').write(s)"
run "M16 REGEN button rewrites the whole 0x1A word (other function bits lost)" "$M
r('jobs[k].newW = (uint16_t)((w0 & ~REGEN_MODE_MASK) | md1);','jobs[k].newW = (uint16_t)(md1);')
r('(!regenPlan || ((jobs[k].oldW ^ jobs[k].newW) & ~REGEN_MODE_MASK))','(0)')
open(p,'w').write(s)"
