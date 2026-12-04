// ============================================================================
// fd_write.h — guarded writes of a few CONFIRMED FarDriver registers (wire or Bluetooth).
//
// Only these dash parameters can ever be written (two independent register maps agree):
//   th_start / th_end  -> reg 0x08 (V x20, low / high byte)
//   line_max           -> reg 0x19 (A x4)       p_cmline -> 0x26 (A x4)   p_cmph -> 0x27 (A x4)
//   t_decel            -> reg 0x2B              t_return -> 0x2C low byte (free throttle)
//   ph_max             -> reg 0x2D (A x4)       t_accel  -> 0x2F
//   ebs_amp (Brake Current) -> reg 0x30 (A)    r_maxbrk (Max Brake Current) -> reg 0x31 (A)
//     regen: 0..30 A, at most 5 A change per save, Brake never above Max Brake
//   REGEN ON/OFF button only: reg 0x1A bits 0-1 = regen mode (3 = on throttle release, 1 = off)
// Save = reg 0xA0 value 0x0488. Every other register / system command is refused in code.
//
// Sequence: SD backup -> write each register -> wait until the controller streams the new
// value back -> only then send SAVE -> check again. Any failure: rewrite the old values and
// never send SAVE (unsaved changes are also lost at power-off). Bike must be stopped,
// throttle released, controller data live — checked before and during the whole sequence.
// ============================================================================
#pragma once
#include <Arduino.h>

bool fdWritable(int paramIdx);            // parameter is on the allow-list
void fdTouch(int paramIdx);               // rider changed this card by hand (+/-, slider, keypad, toggle)
void fdUntouch(int paramIdx);
void fdUntouchAll();                      // READ / UNDO all
bool fdTouched(int paramIdx);
const char* fdSaveTap(bool stopped, bool released, void (*dashSave)());   // settings-page SAVE; returns toast or nullptr

// Build the write plan from the dash cards edited since the last SAVE (call BEFORE fdBase is updated).
// Returns how many registers would be written; msg explains anything skipped (e.g. "TAP READ FIRST").
int  fdWritePlan(char* msg, size_t msgLen);
int  fdWritePending();                    // registers in the current plan
bool fdWritePlanned(int paramIdx);        // this card is part of the current plan
const char* fdWritePlanText();            // e.g. "THR HIGH 4->4.05" — shown before the 2nd SAVE tap
bool fdWriteCommit(bool stopped, bool throttleReleased, char* msg, size_t msgLen);   // start the sequence
void fdWriteCancelPlan();
void fdWriteTick(bool stopped, bool throttleReleased);   // call every loop
bool fdWriteBusy();
void fdWriteReset();                      // forget plan + sequence (dash boot / test bench)

// REGEN ON/OFF button: OFF = regen mode (reg 0x1A bits 0-1) -> 1, as the FarDriver app does; ON = back to the
// mode from before OFF (3 = throttle-release regen if none is remembered). No other bit of 0x1A ever changes.
// Same two-tap / stopped / released / backup / confirm / SAVE / undo sequence as SAVE. Returns the toast.
const char* fdRegenTap(bool stopped, bool released);
int  fdRegenState();                      // 1 = regen on, 0 = off (mode 1), -1 = no controller data
void fdRegenSetRemembered(uint8_t mode);  // boot: the mode kept in NVS (0xFF = none)
bool fdRegenTakeRemembered(uint8_t& mode);   // true once after OFF succeeded: store it in NVS
const char* fdWriteStatus();              // last status line (for the toast)
bool fdWriteTakeStatusChange();           // true once whenever the status line changes
