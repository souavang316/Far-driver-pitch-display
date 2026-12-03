// profiles.h — v1.3 parameter profiles on the SD card (/spotter/profiles/<NAME>.csv)
//   ORIGINAL       : saved automatically the first time every mapped controller setting has been read;
//                    locked (no delete / rename / overwrite). The safety net.
//   DASH DEFAULTS  : the built-in starting values (not a file).
//   user profiles  : SAVE AS / LOAD / RENAME / DELETE.
// LOAD only changes the dash values; SAVE in FarDriver parameters keeps them, UNDO reverses them.
#pragma once
#include <stdint.h>

#define PROF_MAX       24
#define PROF_NAME_LEN  17          // 16 characters + terminator
struct ProfEntry {
    char name[PROF_NAME_LEN];
    char info[28];                 // date, or a short description for the two built-in entries
    bool locked;                   // ORIGINAL
    bool builtin;                  // DASH DEFAULTS (not a file)
};
extern ProfEntry profList[PROF_MAX + 2];
extern int       profCount;

extern float fdDefault[];          // compiled-in default of every parameter (captured at boot)

#ifdef ARDUINO
void profScan();                                 // refresh profList from the card
bool profSave(const char* name);                 // current dash values -> file (overwrites a user profile)
bool profLoad(int entry);                        // entry -> dash values (clamped); not saved yet
bool profDelete(int entry);
bool profRename(int entry, const char* newName);
bool profOriginalExists();
bool profSaveOriginal();                         // controller values (dash defaults where unknown)
void profTick();                                 // every loop: auto-save ORIGINAL once all is read
#endif
bool profNameOk(const char* n);                  // A-Z 0-9 - _ , 1..16 chars, not a reserved name
