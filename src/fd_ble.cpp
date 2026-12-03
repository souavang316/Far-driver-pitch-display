// ============================================================================
// fd_ble.cpp — FarDriver controller over Bluetooth (BLE central), READ-ONLY.
// See fd_ble.h. Protocol facts used here (from public reverse engineering of the
// official app + working ESP32 clients):
//   service 0xFFE0, characteristic 0xFFEC = notify AND write (one characteristic)
//   advertised name contains "YuanQu" (远驱 = FarDriver's maker)
//   frames identical to the wired port; the 8-byte "open" command starts the stream
// ============================================================================
#include "fd_ble.h"
#include "phone_link.h"          // PHONE_DEVICE_NAME (one BLE identity for the dash)
#include "ridelog.h"             // eventLog()
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <freertos/stream_buffer.h>

static const NimBLEUUID FD_SVC((uint16_t)0xFFE0);
static const NimBLEUUID FD_CHR((uint16_t)0xFFEC);

#define FDB_RX_BYTES     4096    // ~250 frames: covers the UI loop's worst stall many times over
#define FDB_SCAN_PICK_MS 2500    // listen this long after the first candidate, then take the strongest
#define FDB_NODATA_MS    3000
#define FDB_BLACKLIST    4       // devices that matched the scan but had no 0xFFEC (e.g. a battery BMS)

struct TxMsg { uint8_t n; uint8_t d[20]; };

static StreamBufferHandle_t rxSb  = nullptr;
static QueueHandle_t        txQ   = nullptr;
static TaskHandle_t         task  = nullptr;

static volatile bool       wantOn   = false;
static volatile bool       holdReq  = false;
static volatile bool       holding  = false;
static volatile bool       forgetReq = false;
static volatile bool       blocked   = false;   // low-memory shutdown: off until restart (not saved)
static volatile FdBleState state    = FDB_OFF;
static volatile int        rssi     = 0;
static volatile bool       linked   = false;
static volatile uint32_t   lastRxMs = 0;
static volatile bool       discFlag = false;

static NimBLEClient*               cli = nullptr;
static NimBLERemoteCharacteristic* chr = nullptr;
static bool                        chrNoRsp = true;

// remembered controller
static char    savedAddr[18] = "";
static uint8_t savedType = 0;
static char    savedName[24] = "";   // the controller may change its address at power-up, so the name counts too

// scan candidate (written by the NimBLE host task, read by our task)
static portMUX_TYPE candMux = portMUX_INITIALIZER_UNLOCKED;
static bool     candValid = false;
static NimBLEAddress candAddr;
static int      candRssi = -127;
static bool     candByName = false;
static uint32_t candFirstMs = 0;
static char     candName[24] = "";

static uint8_t  blk[FDB_BLACKLIST][6]; static uint8_t blkN = 0;

// every device the scan hears (diagnosis): logged once each to events.txt by our task
#define FDB_SEEN 32
struct Seen { uint8_t a[6]; int8_t rssi; bool svc; bool logged; char name[24]; char txt[18]; };
static Seen seen[FDB_SEEN]; static volatile uint8_t seenN = 0;

static bool isBlacklisted(const uint8_t* a) {
    for (uint8_t i = 0; i < blkN; i++) if (memcmp(blk[i], a, 6) == 0) return true;
    return false;
}

static void loadPrefs() {
    Preferences p; p.begin("fdble", true);
    wantOn = true;          // ALWAYS on at power-up (the OFF button only lasts until restart)
    String a = p.getString("addr", "");
    savedType = p.getUChar("atype", 0);
    String nm = p.getString("name", "");
    p.end();
    strncpy(savedAddr, a.c_str(), sizeof(savedAddr) - 1);
    strncpy(savedName, nm.c_str(), sizeof(savedName) - 1);
}
static void savePrefs() {
    Preferences p; p.begin("fdble", false);
    p.putBool("en", wantOn);
    p.putString("addr", savedAddr);
    p.putUChar("atype", savedType);
    p.putString("name", savedName);
    p.end();
}

// ------------------------------------------------------------------ callbacks
static void notifyCB(NimBLERemoteCharacteristic*, uint8_t* d, size_t n, bool) {
    if (rxSb && n) xStreamBufferSend(rxSb, d, n, 0);     // never blocks the BLE host
    lastRxMs = millis();
}

class FdClientCB : public NimBLEClientCallbacks {
    void onDisconnect(NimBLEClient*, int reason) override { discFlag = true; (void)reason; }
};
static FdClientCB clientCB;

static bool nameMatches(const std::string& nm) {
    if (nm.empty()) return false;
    char u[40]; size_t k = 0;
    for (; k < nm.size() && k < sizeof(u) - 1; k++) u[k] = toupper((unsigned char)nm[k]);
    u[k] = 0;
    return strstr(u, "YUANQU") || strstr(u, "FARDRIVER") || strstr(u, "CONTROL");
}

class FdScanCB : public NimBLEScanCallbacks {
    void onResult(const NimBLEAdvertisedDevice* dev) override {
        const uint8_t* a = dev->getAddress().getVal();
        bool byName = nameMatches(dev->getName());
        bool bySvc  = dev->isAdvertisingService(FD_SVC);
        portENTER_CRITICAL(&candMux);
        {
            int i = 0;
            for (; i < seenN; i++) if (memcmp(seen[i].a, a, 6) == 0) break;
            if (i == seenN && seenN < FDB_SEEN) {
                Seen& e = seen[seenN];
                memcpy(e.a, a, 6); e.logged = false; e.svc = bySvc; e.rssi = dev->getRSSI();
                strncpy(e.txt, dev->getAddress().toString().c_str(), sizeof(e.txt) - 1); e.txt[sizeof(e.txt) - 1] = 0;
                std::string nm = dev->getName();
                strncpy(e.name, nm.c_str(), sizeof(e.name) - 1); e.name[sizeof(e.name) - 1] = 0;
                seenN = seenN + 1;
            } else if (i < seenN && seen[i].name[0] == 0 && !dev->getName().empty()) {
                strncpy(seen[i].name, dev->getName().c_str(), sizeof(seen[i].name) - 1);   // name arrived in scan response
                seen[i].logged = false;
            }
        }
        portEXIT_CRITICAL(&candMux);
        if (savedAddr[0]) {                                  // remembered: that controller only (name or address)
            bool same = strcasecmp(dev->getAddress().toString().c_str(), savedAddr) == 0
                     || (savedName[0] && dev->getName() == savedName);
            if (!same) return;
        } else {
            if (!byName && !bySvc) return;
            if (isBlacklisted(a)) return;
        }
        int r = dev->getRSSI();
        portENTER_CRITICAL(&candMux);
        // a name match always beats a service-only match; then the strongest signal wins
        bool better = !candValid || (byName && !candByName) || (byName == candByName && r > candRssi);
        if (better) {
            if (!candValid) candFirstMs = millis();
            candAddr = dev->getAddress();
            candRssi = r; candByName = byName; candValid = true;
            std::string nm = dev->getName();
            strncpy(candName, nm.c_str(), sizeof(candName) - 1); candName[sizeof(candName) - 1] = 0;
        }
        portEXIT_CRITICAL(&candMux);
    }
};
static FdScanCB scanCB;

// ------------------------------------------------------------------ helpers
static void dropLink(const char* why) {
    if (cli) {
        if (cli->isConnected()) cli->disconnect();
        NimBLEDevice::deleteClient(cli);
        cli = nullptr;
    }
    chr = nullptr;
    if (linked && why) eventLog("CTRL BT: link dropped (%s)", why);
    linked = false; rssi = 0;
    xQueueReset(txQ);
}

static void stopScan() {
    NimBLEScan* s = NimBLEDevice::getScan();
    if (s->isScanning()) s->stop();
}

static void startScan() {
    NimBLEScan* s = NimBLEDevice::getScan();
    if (s->isScanning()) return;               // already running: keep the candidate it has found
    portENTER_CRITICAL(&candMux); candValid = false; candByName = false; candRssi = -127; portEXIT_CRITICAL(&candMux);
    s->setScanCallbacks(&scanCB, false);
    s->setActiveScan(true);                  // the name ("YuanQu...") is often in the scan response
    s->setInterval(100);
    s->setWindow(60);
    s->setDuplicateFilter(false);            // keep RSSI updates coming
    s->setMaxResults(0);                     // callbacks only: NEVER keep every device heard in memory
    s->clearResults();                       // (unbounded result storage = slow memory leak while searching)
    s->start(0, false, true);
}

static bool connectTo(const NimBLEAddress& a, const char* name) {
    if (!cli) {
        cli = NimBLEDevice::createClient();
        cli->setClientCallbacks(&clientCB, false);
        cli->setConnectionParams(12, 24, 0, 400);   // 15-30 ms interval, 4 s supervision timeout
        cli->setConnectTimeout(5000);
    }
    discFlag = false;
    if (!cli->connect(a, true, false, true)) { eventLog("CTRL BT: connect to %s failed", a.toString().c_str()); return false; }

    NimBLERemoteService* svc = cli->getService(FD_SVC);
    NimBLERemoteCharacteristic* c = svc ? svc->getCharacteristic(FD_CHR) : nullptr;
    if (c && !c->canNotify()) c = nullptr;
    // 0xFFEC is required: other gear (e.g. an ANT battery BMS hub) also advertises 0xFFE0
    if (!c) {
        eventLog("CTRL BT: %s \"%s\" has no FarDriver data channel - skipping it", a.toString().c_str(), name);
        if (!savedAddr[0] && blkN < FDB_BLACKLIST) memcpy(blk[blkN++], a.getVal(), 6);
        dropLink(nullptr);
        return false;
    }
    if (!c->subscribe(true, notifyCB, false)) {
        eventLog("CTRL BT: subscribe failed");
        dropLink(nullptr);
        return false;
    }
    chr = c;
    chrNoRsp = c->canWriteNoResponse();
    linked = true;
    lastRxMs = millis();
    xStreamBufferReset(rxSb);
    eventLog("CTRL BT: connected to %s \"%s\" (char %s, MTU %u)", a.toString().c_str(), name,
             c->getUUID().toString().c_str(), (unsigned)cli->getMTU());
    bool first = !savedAddr[0];
    if (first || strcasecmp(savedAddr, a.toString().c_str()) != 0 || (name[0] && strcmp(savedName, name) != 0)) {
        strncpy(savedAddr, a.toString().c_str(), sizeof(savedAddr) - 1);   // keep the latest address
        savedType = a.getType();
        if (name[0]) { strncpy(savedName, name, sizeof(savedName) - 1); savedName[sizeof(savedName) - 1] = 0; }
        savePrefs();
        if (first) eventLog("CTRL BT: remembered controller \"%s\" %s", savedName, savedAddr);
    }
    return true;
}

// ------------------------------------------------------------------ task
static void fdBleTask(void*) {
    uint32_t lastRssi = 0, connFails = 0, nextTry = 0, searchSince = 0;
    bool noDataLogged = false, wasOn = false;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(20));

        if (forgetReq) {
            forgetReq = false;
            dropLink("forget");
            stopScan();
            savedAddr[0] = 0; savedType = 0; savedName[0] = 0; blkN = 0;
            savePrefs();
            eventLog("CTRL BT: controller forgotten");
        }

        bool on = wantOn && !holdReq && !blocked;
        if (!on) {
            if (wasOn) {                                   // once, on the way down
                wasOn = false;
                if (cli) dropLink(holdReq ? "paused for phone link" : "turned off");
                if (NimBLEDevice::isInitialized()) stopScan();
            }
            holding = holdReq;
            state = FDB_OFF;
            continue;
        }
        wasOn = true;
        if (!NimBLEDevice::isInitialized()) {
            if (blocked) continue;
            NimBLEDevice::init(PHONE_DEVICE_NAME);
            NimBLEDevice::setPower(9);
        }

        // ---- linked: forward queued writes, watch the link
        if (cli && linked) {
            if (discFlag || !cli->isConnected()) { dropLink("disconnected"); nextTry = millis() + 500; continue; }
            TxMsg m;
            while (xQueueReceive(txQ, &m, 0) == pdTRUE) chr->writeValue(m.d, m.n, !chrNoRsp);
            uint32_t now = millis();
            if (now - lastRssi > 2000) { lastRssi = now; rssi = cli->getRssi(); }
            bool quiet = now - lastRxMs > FDB_NODATA_MS;
            state = quiet ? FDB_NO_DATA : FDB_CONNECTED;
            if (quiet && !noDataLogged) {
                noDataLogged = true;
                eventLog("CTRL BT: connected but no data for %u s (is the FarDriver phone app connected to it?)", FDB_NODATA_MS / 1000);
            }
            if (!quiet) noDataLogged = false;
            continue;
        }

        // ---- diagnosis: write newly heard devices to events.txt
        for (uint8_t i = 0; i < seenN; i++) {
            Seen e; bool doLog = false;
            portENTER_CRITICAL(&candMux);
            if (!seen[i].logged && (seen[i].name[0] || seen[i].svc)) { seen[i].logged = true; e = seen[i]; doLog = true; }
            portEXIT_CRITICAL(&candMux);
            if (doLog)
                eventLog("CTRL BT: heard %s \"%s\" %d dBm%s", e.txt, e.name[0] ? e.name : "(no name)", e.rssi, e.svc ? " [FFE0]" : "");
        }

        // ---- not linked: scan, then connect to the best candidate
        // after 60 s without finding it, search in bursts (10 s on / 20 s off) to go easy on the radio + memory
        if (!searchSince) searchSince = millis();
        if (millis() - searchSince > 60000) {
            uint32_t ph = (millis() - searchSince) % 30000;
            if (ph >= 10000) { stopScan(); state = FDB_SCANNING; continue; }
        }
        if (millis() < nextTry) { state = FDB_SCANNING; continue; }
        state = FDB_SCANNING;
        startScan();
        bool ready; NimBLEAddress a; char nm[24];
        portENTER_CRITICAL(&candMux);
        ready = candValid && (savedAddr[0] || (candByName && millis() - candFirstMs > FDB_SCAN_PICK_MS)
                              || millis() - candFirstMs > 3 * FDB_SCAN_PICK_MS);
        if (ready) { a = candAddr; memcpy(nm, candName, sizeof(nm)); }
        portEXIT_CRITICAL(&candMux);
        if (!ready) continue;

        stopScan();
        state = FDB_CONNECTING;
        if (connectTo(a, nm)) { connFails = 0; noDataLogged = false; searchSince = 0; }
        else {
            connFails++;
            nextTry = millis() + (connFails < 5 ? 1000 : 5000);
        }
    }
}

// ------------------------------------------------------------------ API
void fdBleBegin() {
    loadPrefs();
    rxSb = xStreamBufferCreate(FDB_RX_BYTES, 1);
    txQ  = xQueueCreate(8, sizeof(TxMsg));
    xTaskCreatePinnedToCore(fdBleTask, "fdble", 6144, nullptr, 1, &task, 0);   // core 0, below the UI
    eventLog("CTRL BT: %s%s%s", wantOn ? "on" : "off", savedAddr[0] ? ", remembered " : ", no controller remembered yet",
             savedAddr[0] ? savedAddr : "");
}

void fdBleSetEnabled(bool on) {
    if (on == wantOn) return;
    wantOn = on;
    savePrefs();
    eventLog("CTRL BT: turned %s", on ? "on" : "off");
}

bool fdBleEnabled() { return wantOn && !blocked; }
void fdBleBlock()   { blocked = true; }
void fdBleForget()  { forgetReq = true; }
FdBleState fdBleState() { return state; }
int  fdBleRssi()    { return rssi; }
bool fdBleLinked()  { return linked; }
uint8_t fdBleSeenCount() { return seenN; }
bool fdBleHasSaved() { return savedAddr[0] != 0; }
void fdBleSavedAddr(char* out, size_t n) { strncpy(out, savedAddr, n - 1); out[n - 1] = 0; }
void fdBleSavedName(char* out, size_t n) { strncpy(out, savedName, n - 1); out[n - 1] = 0; }

const char* fdBleStateText() {
    switch (state) {
    case FDB_OFF:        return "CTRL BT OFF";
    case FDB_SCANNING:   return savedAddr[0] ? "CTRL: SEARCHING" : "CTRL: PAIRING...";
    case FDB_CONNECTING: return "CTRL: CONNECTING";
    case FDB_CONNECTED:  return "CTRL: CONNECTED";
    case FDB_NO_DATA:    return "CTRL: NO DATA";
    }
    return "";
}

size_t fdBleRead(uint8_t* buf, size_t max) {
    if (!rxSb) return 0;
    return xStreamBufferReceive(rxSb, buf, max, 0);
}

void fdBleWrite(const uint8_t* d, size_t n) {
    if (!linked || !txQ || n == 0 || n > 20) return;
    TxMsg m; m.n = (uint8_t)n; memcpy(m.d, d, n);
    xQueueSend(txQ, &m, 0);
}

void fdBleHold(bool hold) {
    holdReq = hold;
    if (!hold || !task) return;
    uint32_t t0 = millis();
    while (!holding && millis() - t0 < 2000) delay(10);   // wait until the link is really down
}
