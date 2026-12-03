// profiles.cpp — parameter profiles on the SD card. See profiles.h.
#include <Arduino.h>
#include <SD_MMC.h>
#include <time.h>
#include "profiles.h"
#include "app_state.h"
#include "fd_mirror.h"
#include "ridelog.h"

ProfEntry profList[PROF_MAX + 2];
int       profCount = 0;

static const char* DIR = "/spotter/profiles";

bool profNameOk(const char* n) {
    int len = strlen(n);
    if (len < 1 || len > PROF_NAME_LEN - 1) return false;
    for (int i = 0; i < len; i++) {
        char c = n[i];
        if (!((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-' || c == '_')) return false;
    }
    return strcmp(n, "ORIGINAL") != 0 && strcmp(n, "DASH_DEFAULTS") != 0;
}

static bool sdReady() { LogStatus ls; logGetStatus(ls); return ls.sdOk; }
static void pathOf(const char* name, char* out, int n) { snprintf(out, n, "%s/%s.csv", DIR, name); }

static bool writeFile(const char* name, bool fromController) {
    if (!sdReady()) return false;
    SD_MMC.mkdir("/spotter"); SD_MMC.mkdir(DIR);
    char p[64]; pathOf(name, p, sizeof(p));
    File f = SD_MMC.open(p, FILE_WRITE);
    if (!f) return false;
    f.printf("# SPOTTER %s parameter profile: %s\n", FW_VERSION, name);
    f.println("key,value,source");
    for (int i = 0; i < FD_PARAM_COUNT; i++) {
        float v = fdParams[i].val; const char* src = "dash";
        if (fromController) {
            float cv;
            if (fdCtrlValue(i, cv)) { v = cv; src = "controller"; } else v = fdDefault[i];
        }
        f.printf("%s,%.4f,%s\n", fdParams[i].key, v, src);
    }
    f.close();
    Serial.printf("[prof] saved %s\n", p);
    return true;
}

bool profSave(const char* name) { return profNameOk(name) && writeFile(name, false); }

bool profOriginalExists() {
    if (!sdReady()) return false;
    char p[64]; pathOf("ORIGINAL", p, sizeof(p));
    return SD_MMC.exists(p);
}
bool profSaveOriginal() { return writeFile("ORIGINAL", true); }

static void fmtDate(time_t t, char* out, int n) {
    if (t < 1700000000) { snprintf(out, n, "saved profile"); return; }   // card / clock had no date
    struct tm tm; localtime_r(&t, &tm);
    int h = tm.tm_hour % 12; if (!h) h = 12;
    static const char* M[12] = { "Jan","Feb","Mar","Apr","May","Jun","Jul","Aug","Sep","Oct","Nov","Dec" };
    snprintf(out, n, "%s %d  %d:%02d %s", M[tm.tm_mon], tm.tm_mday, h, tm.tm_min, tm.tm_hour < 12 ? "AM" : "PM");
}

void profScan() {
    profCount = 0;
    if (profOriginalExists()) {
        ProfEntry& e = profList[profCount++];
        strcpy(e.name, "ORIGINAL"); strcpy(e.info, "Controller as first read"); e.locked = true; e.builtin = false;
    }
    {
        ProfEntry& e = profList[profCount++];
        strcpy(e.name, "DASH DEFAULTS"); strcpy(e.info, "Built-in starting values"); e.locked = true; e.builtin = true;
    }
    if (!sdReady()) return;
    File d = SD_MMC.open(DIR);
    if (!d || !d.isDirectory()) return;
    int first = profCount;
    for (File f = d.openNextFile(); f && profCount < PROF_MAX + 2; f = d.openNextFile()) {
        const char* fn = f.name();
        int len = strlen(fn);
        if (!f.isDirectory() && len > 4 && strcasecmp(fn + len - 4, ".csv") == 0) {
            char nm[PROF_NAME_LEN]; int k = len - 4 < PROF_NAME_LEN - 1 ? len - 4 : PROF_NAME_LEN - 1;
            memcpy(nm, fn, k); nm[k] = 0;
            if (strcmp(nm, "ORIGINAL") != 0) {
                ProfEntry& e = profList[profCount++];
                strcpy(e.name, nm); fmtDate(f.getLastWrite(), e.info, sizeof(e.info)); e.locked = false; e.builtin = false;
            }
        }
        f.close();
    }
    d.close();
    // user profiles alphabetical
    for (int a = first; a < profCount; a++)
        for (int b = a + 1; b < profCount; b++)
            if (strcmp(profList[b].name, profList[a].name) < 0) { ProfEntry t = profList[a]; profList[a] = profList[b]; profList[b] = t; }
}

bool profLoad(int idx) {
    if (idx < 0 || idx >= profCount) return false;
    const ProfEntry& e = profList[idx];
    if (e.builtin) { for (int i = 0; i < FD_PARAM_COUNT; i++) fdSetVal(i, fdDefault[i]); return true; }
    char p[64]; pathOf(e.name, p, sizeof(p));
    File f = SD_MMC.open(p, FILE_READ);
    if (!f) return false;
    int n = 0;
    while (f.available()) {
        String line = f.readStringUntil('\n');
        if (line.length() < 3 || line[0] == '#' || line.startsWith("key,")) continue;
        int c1 = line.indexOf(','); if (c1 < 1) continue;
        int c2 = line.indexOf(',', c1 + 1);
        String key = line.substring(0, c1);
        float v = line.substring(c1 + 1, c2 < 0 ? line.length() : c2).toFloat();
        int i = fdIdx(key.c_str());
        if (i >= 0) { fdSetVal(i, v); n++; }
    }
    f.close();
    Serial.printf("[prof] loaded %s (%d values)\n", e.name, n);
    return n > 0;
}

bool profDelete(int idx) {
    if (idx < 0 || idx >= profCount || profList[idx].locked) return false;
    char p[64]; pathOf(profList[idx].name, p, sizeof(p));
    return SD_MMC.remove(p);
}

bool profRename(int idx, const char* nn) {
    if (idx < 0 || idx >= profCount || profList[idx].locked || !profNameOk(nn)) return false;
    char a[64], b[64]; pathOf(profList[idx].name, a, sizeof(a)); pathOf(nn, b, sizeof(b));
    if (SD_MMC.exists(b)) return false;
    return SD_MMC.rename(a, b);
}

void profTick() {
    static uint32_t last = 0; static bool done = false;
    if (done || millis() - last < 2000) return;
    last = millis();
    if (!sdReady() || !fd.commsActive) return;
    if (profOriginalExists()) { done = true; return; }
    if (fdMappedCount() > 0 && fdMappedSeen() >= fdMappedCount()) {
        done = profSaveOriginal();
        if (done) {
            char nm[40]; fdBackupToSd(nm, sizeof(nm));             // and a raw memory backup next to it
            toastMessage = "ORIGINAL PROFILE SAVED"; showSaveToast = true; toastTimer = millis();
        }
    }
}
