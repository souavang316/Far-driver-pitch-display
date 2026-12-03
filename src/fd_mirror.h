// fd_mirror.h — v1.3 stage 1: where each dash parameter lives in the FarDriver controller's memory,
// read-only. Addresses and bit fields come from github.com/jackhumbert/fardriver-controllers
// (fardriver.hpp). None of them is trusted yet: compare each card against the FarDriver app first.
#pragma once
#include <stdint.h>

void fdMirrorInit();                         // resolve the address map to parameter indices (after fdIndexInit)
bool fdIsMapped(int paramIdx);               // parameter has a known controller address
bool fdCtrlValue(int paramIdx, float& out);  // controller's value (false = unmapped or not received yet)
int  fdMappedCount();
bool fdParamField(int paramIdx, uint8_t& addr, uint8_t& shift, uint8_t& bits, float& mul, bool& isSigned, bool& isTempF);
uint16_t fdMemSeenCount();                  // controller memory words received (fd_proto.cpp)
int  fdMappedSeen();                         // mapped parameters whose address has been received
int  fdReadAllFromController();              // copy every received controller value into the dash; returns count
bool fdBackupToSd(char* nameOut, int nameLen); // full memory + parameter list to /spotter/fd_backup_*.csv
