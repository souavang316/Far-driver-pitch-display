// ============================================================================
// phone_link.cpp — Android (Chronos) + iPhone (ANCS/AMS) over one NimBLE server
// ============================================================================
#include "phone_link.h"
#if PHONE_LINK_ENABLED
#include <Arduino.h>
#include <NimBLEDevice.h>
#include <ChronosESP32.h>
#include "fd_ble.h"
#include <string.h>
#include <sys/time.h>
#include <time.h>
#include "phone_link.h"

// ---------------------------------------------------------------- UUIDs ----
// Apple Notification Center Service (ANCS)
#define ANCS_SVC   "7905F431-B5CE-4E99-A40F-4B1E122D00D0"
#define ANCS_NS    "9FBF120D-6301-42D9-8C58-25E699A21DBD"   // Notification Source (notify)
#define ANCS_CP    "69D1D8F3-45E1-49A8-9821-9BBDFDAAD9D9"   // Control Point (write w/ rsp)
#define ANCS_DS    "22EAC6E9-24D6-4BB5-BE44-B36ACE7C7BFB"   // Data Source (notify)
// Apple Media Service (AMS)
#define AMS_SVC    "89D3502B-0F36-433A-8EF4-C502AD55F8DC"
#define AMS_RC     "9B3C81D8-57B1-4A8A-B8DF-0E56F7CA51C2"   // Remote Command
#define AMS_EU     "2F7CABCE-808D-411F-9A0C-BB92BA96C102"   // Entity Update

// ANCS UUID little-endian, for the "service solicitation" advert that makes
// the dash appear in iPhone Settings > Bluetooth.
static const uint8_t ANCS_SOLICIT[18] = {
    17, 0x15,
    0xD0, 0x00, 0x2D, 0x12, 0x1E, 0x4B, 0x0F, 0xA4, 0x99, 0x4E, 0xCE, 0xB5, 0x31, 0xF4, 0x05, 0x79
};

// ---------------------------------------------------------------- state ----
static ChronosESP32 chronos(PHONE_DEVICE_NAME);
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
#define LOCK()   portENTER_CRITICAL(&mux)
#define UNLOCK() portEXIT_CRITICAL(&mux)

static PhoneStatus st;

#define INBOX_N 6
#define HIST_N  8
static PhoneNotif inbox[INBOX_N]; static uint8_t inHead = 0, inCount = 0;
static PhoneNotif hist[HIST_N];   static uint8_t histCount = 0;

static volatile bool enabled    = false;
static volatile bool workerBusy = false;
static TaskHandle_t  workerTask = nullptr;
static QueueHandle_t uidQ = nullptr;      // ANCS notification UIDs to fetch
static QueueHandle_t cmdQ = nullptr;      // AMS remote commands

// iOS link (owned by worker task)
static uint16_t iosHandle = BLE_HS_CONN_HANDLE_NONE;
static NimBLERemoteCharacteristic *ancsCP = nullptr, *amsRC = nullptr;

// ANCS uid -> category, so the Data Source parser knows what it got
struct UidCat { uint32_t uid; uint8_t cat; };
static UidCat uidCats[8]; static uint8_t uidCatIdx = 0;
static uint32_t callUid = 0xFFFFFFFF;
static volatile bool timeSynced = false;

// Data Source reassembly (written only from the NimBLE host task)
static uint8_t dsBuf[512]; static size_t dsLen = 0;

// --------------------------------------------------------------- helpers ----
static void copyStr(char* dst, size_t n, const char* src, size_t srcLen = (size_t)-1) {
    if (!src) { dst[0] = 0; return; }
    size_t l = strnlen(src, srcLen == (size_t)-1 ? n - 1 : (srcLen < n - 1 ? srcLen : n - 1));
    memcpy(dst, src, l); dst[l] = 0;
    for (size_t i = 0; i < l; i++) if (dst[i] == '\n' || dst[i] == '\r') dst[i] = ' ';
}

static void pushNotif(const PhoneNotif& n) {
    LOCK();
    uint8_t slot = (inHead + inCount) % INBOX_N;
    if (inCount == INBOX_N) { inHead = (inHead + 1) % INBOX_N; slot = (inHead + inCount - 1) % INBOX_N; }
    else inCount++;
    inbox[slot] = n;
    for (int i = HIST_N - 1; i > 0; i--) hist[i] = hist[i - 1];
    hist[0] = n; if (histCount < HIST_N) histCount++;
    UNLOCK();
}

// Friendly names for common iOS bundle ids
static void iosAppName(const char* bundle, char* out, size_t n) {
    struct { const char* id; const char* name; } map[] = {
        {"com.apple.MobileSMS", "MESSAGES"}, {"com.apple.mobilephone", "PHONE"},
        {"com.apple.mobilemail", "MAIL"},    {"net.whatsapp.WhatsApp", "WHATSAPP"},
        {"com.facebook.Messenger", "MESSENGER"}, {"com.burbn.instagram", "INSTAGRAM"},
        {"com.toyopagroup.picaboo", "SNAPCHAT"}, {"ph.telegra.Telegraph", "TELEGRAM"},
        {"com.apple.facetime", "FACETIME"},  {"com.google.Gmail", "GMAIL"},
    };
    for (auto& m : map) if (strcmp(bundle, m.id) == 0) { copyStr(out, n, m.name); return; }
    const char* dot = strrchr(bundle, '.');
    copyStr(out, n, dot ? dot + 1 : bundle);
    for (char* p = out; *p; p++) if (*p >= 'a' && *p <= 'z') *p -= 32;
}

// ======================================================= ANDROID (Chronos) ==
static void onChronosConnection(bool c) {
    LOCK();
    st.connected = c;
    if (!c) { st.kind = PH_NONE; st.secured = false; st.hasMusic = false; st.playing = false;
              st.ringing = false; st.name[0] = 0; st.battery = -1; st.title[0] = st.artist[0] = 0; }
    UNLOCK();
}

static void onChronosNotification(Notification n) {
    PhoneNotif p;
    copyStr(p.app, sizeof(p.app), n.app.c_str());
    for (char* c = p.app; *c; c++) if (*c >= 'a' && *c <= 'z') *c -= 32;
    copyStr(p.title, sizeof(p.title), n.title.c_str());
    copyStr(p.msg, sizeof(p.msg), n.message.c_str());
    p.category = 4; p.rxMs = millis();
    pushNotif(p);
    LOCK(); if (st.kind == PH_NONE) st.kind = PH_ANDROID; UNLOCK();
}

static void onChronosConfig(Config c, uint32_t a, uint32_t) {
    if (c == CF_TIME && a == 1) timeSynced = true;          // Chronos just set the system clock
}

static void onChronosRinger(String caller, bool ringing) {
    LOCK(); st.ringing = ringing; copyStr(st.caller, sizeof(st.caller), caller.c_str()); UNLOCK();
}

// =========================================================== iPHONE (ANCS) ==
static void ancsNotificationSource(NimBLERemoteCharacteristic*, uint8_t* d, size_t len, bool) {
    if (len < 8) return;
    uint8_t  evt = d[0], flags = d[1], cat = d[2];
    uint32_t uid = d[4] | (d[5] << 8) | (d[6] << 16) | ((uint32_t)d[7] << 24);
    if (evt == 0 /*added*/ && !(flags & 0x04) /*not pre-existing*/) {
        uidCats[uidCatIdx++ & 7] = { uid, cat };
        if (cat == 1 /*incoming call*/) callUid = uid;
        xQueueSend(uidQ, &uid, 0);          // worker fetches title/message
    } else if (evt == 2 /*removed*/ && uid == callUid) {
        LOCK(); st.ringing = false; UNLOCK();
        callUid = 0xFFFFFFFF;
    }
}

static void ancsDataSource(NimBLERemoteCharacteristic*, uint8_t* d, size_t len, bool) {
    if (dsLen + len > sizeof(dsBuf)) dsLen = 0;
    memcpy(dsBuf + dsLen, d, len); dsLen += len;
    if (dsLen < 5 || dsBuf[0] != 0) { if (dsLen >= 1 && dsBuf[0] != 0) dsLen = 0; return; }

    uint32_t uid = dsBuf[1] | (dsBuf[2] << 8) | (dsBuf[3] << 16) | ((uint32_t)dsBuf[4] << 24);
    const uint8_t* attr[4] = {nullptr}; uint16_t alen[4] = {0};
    size_t i = 5;
    for (int k = 0; k < 3; k++) {                       // we asked for AppId, Title, Message
        if (i + 3 > dsLen) return;                      // wait for the next packet
        uint8_t id = dsBuf[i]; uint16_t l = dsBuf[i + 1] | (dsBuf[i + 2] << 8);
        if (i + 3 + l > dsLen) return;
        if (id < 4) { attr[id] = dsBuf + i + 3; alen[id] = l; }
        i += 3 + l;
    }
    dsLen = 0;

    char bundle[48]; copyStr(bundle, sizeof(bundle), (const char*)attr[0], alen[0]);
    uint8_t cat = 0;
    for (auto& u : uidCats) if (u.uid == uid) cat = u.cat;

    if (cat == 1) {                                     // incoming call -> caller name in Title
        LOCK(); st.ringing = true; copyStr(st.caller, sizeof(st.caller), (const char*)attr[1], alen[1]); UNLOCK();
        return;
    }
    PhoneNotif p;
    iosAppName(bundle, p.app, sizeof(p.app));
    copyStr(p.title, sizeof(p.title), (const char*)attr[1], alen[1]);
    copyStr(p.msg, sizeof(p.msg), (const char*)attr[3], alen[3]);
    p.category = cat; p.rxMs = millis();
    pushNotif(p);
}

// ============================================================ iPHONE (AMS) ==
static void amsEntityUpdate(NimBLERemoteCharacteristic*, uint8_t* d, size_t len, bool) {
    if (len < 3) return;
    uint8_t ent = d[0], att = d[1];
    const char* v = (const char*)(d + 3); size_t vl = len - 3;
    LOCK();
    st.hasMusic = true;
    if (ent == 2 && att == 0) copyStr(st.artist, sizeof(st.artist), v, vl);
    else if (ent == 2 && att == 2) copyStr(st.title, sizeof(st.title), v, vl);
    else if (ent == 0 && att == 0) copyStr(st.app, sizeof(st.app), v, vl);
    else if (ent == 0 && att == 1) st.playing = (vl > 0 && v[0] == '1');   // "state,rate,elapsed"
    UNLOCK();
}

static void batteryNotify(NimBLERemoteCharacteristic*, uint8_t* d, size_t len, bool) {
    if (len) { LOCK(); st.battery = (int8_t)d[0]; UNLOCK(); }
}

// Runs in the worker task: probe a freshly connected central for Apple services
static void setupIos(uint16_t h) {
    NimBLEServer* srv = NimBLEDevice::getServer();
    if (!srv) return;
    NimBLEConnInfo ci = srv->getPeerInfoByHandle(h);
    NimBLEClient* cl = srv->getClient(ci);
    if (!cl) return;

    NimBLERemoteService* ancs = cl->getService(ANCS_SVC);
    if (!ancs) return;                                   // not an iPhone -> leave it to Chronos

    // Encrypt + bond. iOS shows "Pair DKD-DASH?" the first time.
    if (!srv->getPeerInfoByHandle(h).isEncrypted()) {
        if (!cl->secureConnection()) return;
    }
    LOCK(); st.kind = PH_IOS; st.secured = true; UNLOCK();

    // ANCS: subscribe Data Source first (per Apple spec), then Notification Source
    NimBLERemoteCharacteristic* ds = ancs->getCharacteristic(ANCS_DS);
    NimBLERemoteCharacteristic* ns = ancs->getCharacteristic(ANCS_NS);
    ancsCP = ancs->getCharacteristic(ANCS_CP);
    if (ds) ds->subscribe(true, ancsDataSource, true);
    if (ns) ns->subscribe(true, ancsNotificationSource, true);

    // AMS: now-playing + remote
    if (NimBLERemoteService* ams = cl->getService(AMS_SVC)) {
        amsRC = ams->getCharacteristic(AMS_RC);
        NimBLERemoteCharacteristic* eu = ams->getCharacteristic(AMS_EU);
        if (eu && eu->subscribe(true, amsEntityUpdate, true)) {
            const uint8_t track[]  = { 2, 0, 2 };        // Track: Artist, Title
            const uint8_t player[] = { 0, 0, 1 };        // Player: Name, PlaybackInfo
            eu->writeValue(track, sizeof(track), true);
            eu->writeValue(player, sizeof(player), true);
        }
    }

    // Phone battery + name (standard services, optional)
    if (NimBLERemoteService* bs = cl->getService("180F")) {
        if (NimBLERemoteCharacteristic* lvl = bs->getCharacteristic("2A19")) {
            NimBLEAttValue v = lvl->readValue();
            if (v.length()) { LOCK(); st.battery = (int8_t)v.data()[0]; UNLOCK(); }
            if (lvl->canNotify()) lvl->subscribe(true, batteryNotify, true);
        }
    }
    if (NimBLERemoteService* gap = cl->getService("1800")) {
        if (NimBLERemoteCharacteristic* nm = gap->getCharacteristic("2A00")) {
            NimBLEAttValue v = nm->readValue();
            LOCK(); copyStr(st.name, sizeof(st.name), (const char*)v.data(), v.length()); UNLOCK();
        }
    }
    if (!st.name[0]) { LOCK(); copyStr(st.name, sizeof(st.name), "iPhone"); UNLOCK(); }

    // Current Time Service -> set the dash clock (iPhone local time)
    if (NimBLERemoteService* cts = cl->getService("1805")) {
        if (NimBLERemoteCharacteristic* ct = cts->getCharacteristic("2A2B")) {
            NimBLEAttValue v = ct->readValue();
            if (v.length() >= 7) {
                const uint8_t* d = v.data();
                struct tm t = {};
                t.tm_year = (d[0] | (d[1] << 8)) - 1900; t.tm_mon = d[2] - 1; t.tm_mday = d[3];
                t.tm_hour = d[4]; t.tm_min = d[5]; t.tm_sec = d[6];
                if (t.tm_year >= 125) { struct timeval tv = { mktime(&t), 0 }; settimeofday(&tv, nullptr); timeSynced = true; }
            }
        }
    }
}

static void requestAncsAttrs(uint32_t uid) {
    if (!ancsCP) return;
    const uint8_t cmd[] = {
        0,                                               // CommandID: GetNotificationAttributes
        (uint8_t)uid, (uint8_t)(uid >> 8), (uint8_t)(uid >> 16), (uint8_t)(uid >> 24),
        0,                                               // AppIdentifier
        1, 48, 0,                                        // Title,   max 48
        3, 160, 0                                        // Message, max 160
    };
    ancsCP->writeValue(cmd, sizeof(cmd), true);
}

static void workerLoop(void*) {
    for (;;) {
        if (!enabled) { vTaskDelay(pdMS_TO_TICKS(200)); continue; }
        workerBusy = true;
        NimBLEServer* srv = NimBLEDevice::getServer();
        uint16_t h = BLE_HS_CONN_HANDLE_NONE;
        if (srv && srv->getConnectedCount() > 0) h = srv->getPeerDevices()[0];

        if (h != iosHandle) {                           // connect / disconnect edge
            iosHandle = h; ancsCP = nullptr; amsRC = nullptr; dsLen = 0;
            xQueueReset(uidQ); xQueueReset(cmdQ);
            if (h != BLE_HS_CONN_HANDLE_NONE) {
                workerBusy = false; vTaskDelay(pdMS_TO_TICKS(1500)); workerBusy = true;   // let the link settle
                if (enabled) setupIos(h);
            }
        }
        uint32_t uid;
        while (ancsCP && xQueueReceive(uidQ, &uid, 0) == pdTRUE) { requestAncsAttrs(uid); vTaskDelay(pdMS_TO_TICKS(30)); }
        uint8_t c;
        while (amsRC && xQueueReceive(cmdQ, &c, 0) == pdTRUE) amsRC->writeValue(&c, 1, true);
        workerBusy = false;
        vTaskDelay(pdMS_TO_TICKS(25));
    }
}

// ================================================================ control ==
static bool chronosUp = false;   // GATT server + Chronos services created
static bool parked    = false;   // phone side "off" but the stack kept alive for the controller link

static void startRadio() {
    if (chronosUp && parked && NimBLEDevice::isInitialized()) {      // just come back out of park
        parked = false;
        NimBLEDevice::getAdvertising()->start();
        LOCK(); st.enabled = true; UNLOCK();
        enabled = true;
        return;
    }
    // The GATT server can only be built with no BLE links up -> drop the controller link for a moment
    bool held = fdBleEnabled();
    if (held) fdBleHold(true);

    chronos.setConnectionCallback(onChronosConnection);
    chronos.setNotificationCallback(onChronosNotification);
    chronos.setRingerCallback(onChronosRinger);
    chronos.setConfigurationCallback(onChronosConfig);
    chronos.begin();
    chronos.setNotifyBattery(true);

    // Bonding with "Just Works" pairing (no keypad on the dash)
    NimBLEDevice::setSecurityAuth(true, false, true);
    NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);

    // Scan response: name + ANCS solicitation so iOS lists us in Settings > Bluetooth
    NimBLEAdvertising* adv = NimBLEDevice::getAdvertising();
    adv->stop();
    NimBLEAdvertisementData sr;
    sr.setName(PHONE_DEVICE_NAME);
    sr.addData(ANCS_SOLICIT, sizeof(ANCS_SOLICIT));
    adv->setScanResponseData(sr);
    adv->start();

    chronosUp = true; parked = false;
    if (held) fdBleHold(false);
    LOCK(); st.enabled = true; UNLOCK();
    enabled = true;
}

static void stopRadio() {
    enabled = false;
    unsigned long t0 = millis();
    while (workerBusy && millis() - t0 < 3000) delay(5);   // let the worker finish its GATT op
    iosHandle = BLE_HS_CONN_HANDLE_NONE; ancsCP = nullptr; amsRC = nullptr;
    if (fdBleEnabled() && chronosUp) {
        // controller link still needs the radio: stop advertising + drop the phone, keep the stack
        NimBLEDevice::getAdvertising()->stop();
        if (NimBLEServer* srv = NimBLEDevice::getServer())
            for (uint16_t h : srv->getPeerDevices()) srv->disconnect(h);
        parked = true;
    } else {
        chronos.stop(true);
        chronosUp = false; parked = false;
    }
    onChronosConnection(false);
    LOCK(); st.enabled = false; UNLOCK();
}

void phoneBegin(bool on) {
    uidQ = xQueueCreate(8, sizeof(uint32_t));
    cmdQ = xQueueCreate(8, sizeof(uint8_t));
    xTaskCreatePinnedToCore(workerLoop, "phone", 6144, nullptr, 1, &workerTask, 0);   // core 0
    if (on) startRadio();
}

void phoneSetEnabled(bool on) {
    if (on && !enabled) startRadio();
    else if (!on && enabled) stopRadio();
}

void phoneForget() {
    if (!enabled) { NimBLEDevice::deleteAllBonds(); return; }
    if (NimBLEServer* srv = NimBLEDevice::getServer())
        for (uint16_t h : srv->getPeerDevices()) srv->disconnect(h);
    NimBLEDevice::deleteAllBonds();
}

void phoneCommand(PhoneCmd c) {
    PhoneKind k; LOCK(); k = st.kind; UNLOCK();
    if (k == PH_IOS) {
        static const uint8_t AMS_ID[5] = { 2 /*toggle*/, 3 /*next*/, 4 /*prev*/, 5 /*vol+*/, 6 /*vol-*/ };
        uint8_t id = AMS_ID[c];
        xQueueSend(cmdQ, &id, 0);
    } else if (k == PH_ANDROID || chronos.isConnected()) {
        static const Control CH[5] = { MUSIC_TOGGLE, MUSIC_NEXT, MUSIC_PREVIOUS, VOLUME_UP, VOLUME_DOWN };
        chronos.musicControl(CH[c]);
    }
}

void phoneLoop() {
    if (!enabled) return;
    chronos.loop();
    // Android details come from the Chronos app
    if (chronos.isConnected()) {
        PhoneKind k; LOCK(); k = st.kind; UNLOCK();
        if (k != PH_IOS && chronos.isSubscribed()) {
            static uint32_t lastPoll = 0;
            if (millis() - lastPoll > 500) {
                lastPoll = millis();
                PhoneInfo& pi = chronos.getPhoneInfo();
                MusicInfo& mi = chronos.getMusicInfo();
                LOCK();
                st.kind = PH_ANDROID;
                if (pi.model.length()) copyStr(st.name, sizeof(st.name), pi.model.c_str());
                else if (!st.name[0]) copyStr(st.name, sizeof(st.name), "Android");
                st.battery = (int8_t)chronos.getPhoneBattery();
                if (mi.title.length()) {
                    st.hasMusic = true;
                    copyStr(st.title, sizeof(st.title), mi.title.c_str());
                    copyStr(st.artist, sizeof(st.artist), mi.artist.c_str());
                    copyStr(st.app, sizeof(st.app), mi.appName.c_str());
                    st.playing = mi.state != 0;
                }
                UNLOCK();
            }
        }
    }
}

void phoneGetStatus(PhoneStatus& out) { LOCK(); out = st; UNLOCK(); }

bool phonePopNotif(PhoneNotif& out) {
    bool got = false;
    LOCK();
    if (inCount) { out = inbox[inHead]; inHead = (inHead + 1) % INBOX_N; inCount--; got = true; }
    UNLOCK();
    return got;
}

int phoneGetHistory(PhoneNotif* out, int max) {
    LOCK();
    int n = histCount < max ? histCount : max;
    for (int i = 0; i < n; i++) out[i] = hist[i];
    UNLOCK();
    return n;
}

bool phoneTakeTimeSync() { if (!timeSynced) return false; timeSynced = false; return true; }

#else   // ---------------- PHONE LINK BUILT OUT (PHONE_LINK_ENABLED 0) ----------------
// Phone notifications / music / clock sync are not used on this bike. Building them out
// frees ~20 KB of internal RAM (6 KB worker stack, Chronos library state, inbox/history,
// queues) for the controller Bluetooth link. Set PHONE_LINK_ENABLED 1 to bring it back.
#include <Arduino.h>
#include "phone_link.h"
void phoneBegin(bool) {}
void phoneLoop() {}
void phoneSetEnabled(bool) {}
void phoneForget() {}
void phoneCommand(PhoneCmd) {}
void phoneGetStatus(PhoneStatus& out) { out = PhoneStatus(); }
bool phonePopNotif(PhoneNotif&) { return false; }
int  phoneGetHistory(PhoneNotif*, int) { return 0; }
bool phoneTakeTimeSync() { return false; }
#endif
