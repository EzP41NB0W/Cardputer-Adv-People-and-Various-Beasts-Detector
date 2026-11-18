// ═══════════════════════════════════════════════════════════════════════
//  RD-03D RADAR v4.0 — "People & Various Beasts Detector"
//  M5Stack Cardputer ADV
//
//  Version history (full detail in knowledge-base/projects/radar/handoff.md):
//  - v3.0  I2C fix (M5.Imu API, shared bus), UART capped 256B/loop
//  - v3.1  radarSerial = Serial1 macro (conflicting UART1 objects)
//  - v3.2  tuning menu: Hold/Confirm/Smooth/MinSpd, range 1-8m
//  - v3.3  WiFi screen mirror (M5Canvas offscreen buffer + BMP over HTTP)
//  - v3.4  gate-sensitivity probe — settled dead end, kept for reference
//  - v3.5  field tuning: Hold 5000/Smooth 1.0 defaults, heading sign flip,
//          Y-negation angle fix, pin swap (see pin comment below)
//
//  v4.0 — fable overhaul (GUI restructure + conventions compliance):
//  - Single drawCurrent() dispatcher: screen functions only compose into
//    the canvas, ONE pushSprite per frame, all modes (incl. menu) drawn
//    in the 20fps loop. Overlays (help/toast) composite into the same
//    frame — the two-push overlay flicker bug hit klipputer/joegrow/
//    range-toolkit before, this never lets it happen here.
//  - setTextWrap(false) after createSprite (wrap-smear prevention).
//  - ESC now accepts HID 0x35 (this keyboard's real ESC) as well as 0x29 —
//    ESC in the menu literally never fired before.
//  - Battery % top-right (red <20%), like every other firmware on this unit.
//  - AdjustRepeater (from range-toolkit) — hold ,// to repeat-adjust.
//  - Beep moved out of drawTargets() into loop() — detection alerts now
//    sound in menu/debug too, and close targets beep faster.
//  - Radar view: fading sweep trail, new-contact echo ping, target trails,
//    world-forward marker, outer-ring range label, proximity border pulse.
//  - Menu: slider bars for numeric items, brightness setting, corrected
//    footer hints. Boot: no more text-smear from the WiFi status line.
//  - '0' = help overlay, toasts for range/heading feedback.
//
//  NOTE: this board has NO usable PSRAM (Stamp-S3A / ESP32-S3FN8). The
//  canvas sprite (~65KB) + WiFi stack are real heap pressure on ~320KB
//  usable RAM — no new big buffers were added in v4.0 (trails etc. are
//  a few hundred bytes total).
// ═══════════════════════════════════════════════════════════════════════

#include <M5Cardputer.h>
#include <WiFi.h>
#include <WebServer.h>
#include "rd03d.h"

// ─── Pins ──────────────────────────────────────────────────────────
// Official EXT 14P pinmap: G13 = RX, G15 = TX (the header on the Cardputer ADV).
// If you get no data with correct power, your connector may be wired the other
// way round: swap the two numbers below. See the README, "Wiring".
#define RADAR_RX_PIN  13
#define RADAR_TX_PIN  15

// ─── Display ─────────────────────────────────────────────────────────
#define SCR_W  240
#define SCR_H  135
#define RADAR_CX  90
#define RADAR_CY  65
#define RADAR_R   58
#define INFO_X    160

M5Canvas canvas(&M5Cardputer.Display);   // offscreen buffer — all drawing goes here

// Per-channel RGB565 brightness scale — the old `(c >> 1) & 0x7BEF` trick
// only halves; this gives arbitrary fade for sweep trails / held targets.
static uint16_t dim565(uint16_t c, float f) {
    if (f <= 0.0f) return 0;
    if (f >= 1.0f) return c;
    uint16_t r = (uint16_t)(((c >> 11) & 0x1F) * f);
    uint16_t g = (uint16_t)(((c >> 5)  & 0x3F) * f);
    uint16_t b = (uint16_t)((c & 0x1F) * f);
    return (r << 11) | (g << 5) | b;
}

// ─── WiFi screen mirror ────────────────────────────────────────────────
WebServer server(80);
bool wifiOK = false;

void handleRoot() {
    String html =
        "<html><head><title>RD-03D Mirror</title>"
        "<meta name='viewport' content='width=device-width,initial-scale=1'>"
        "<style>body{background:#111;text-align:center;font-family:monospace;color:#0f0;margin:0;padding:20px}"
        "img{width:90vw;max-width:720px;image-rendering:pixelated;border:2px solid #0f0}</style>"
        "<script>"
        "var img;"
        "function nextFrame(){ img.src='/screen.bmp?'+Date.now(); }"
        "window.onload=function(){"
        "  img=document.getElementById('s');"
        // Chain off onload/onerror instead of a fixed setInterval — this
        // self-paces to whatever frame time is actually achievable
        // instead of piling up overlapping requests against the ESP32's
        // single-threaded WebServer.
        "  img.onload=nextFrame;"
        "  img.onerror=function(){ setTimeout(nextFrame,250); };"
        "  nextFrame();"
        "};"
        "</script>"
        "</head><body><h3>RD-03D Radar — live mirror</h3>"
        "<img id='s'></body></html>";
    server.send(200, "text/html", html);
}

// Streams the current canvas buffer as a 24-bit BMP. Batches several rows
// per client.write() call (was 135 separate 720-byte writes/frame — tiny
// TCP sends + Nagle + delayed ACKs made the mirror unusably slow).
// ROWS_PER_CHUNK keeps the extra buffer small — no PSRAM on this board,
// so a full second ~97KB frame buffer was deliberately avoided.
void handleScreenBmp() {
    const int w = SCR_W, h = SCR_H;
    const int rowBytes = w * 3;                  // 720, multiple of 4 — no BMP row padding needed
    const uint32_t pixelDataSize = (uint32_t)rowBytes * h;
    const uint32_t fileSize = 54 + pixelDataSize;

    uint8_t header[54] = {0};
    header[0] = 'B'; header[1] = 'M';
    *(uint32_t*)&header[2]  = fileSize;
    *(uint32_t*)&header[10] = 54;                // pixel data offset
    *(uint32_t*)&header[14] = 40;                // DIB header size
    *(int32_t*) &header[18] = w;
    *(int32_t*) &header[22] = h;
    header[26] = 1;                              // color planes
    header[28] = 24;                             // bits per pixel
    *(uint32_t*)&header[34] = pixelDataSize;

    uint16_t *buf = (uint16_t*)canvas.getBuffer();  // RGB565, top-to-bottom, row-major
    if (!buf) { server.send(500, "text/plain", "no buffer"); return; }

    WiFiClient client = server.client();
    client.setNoDelay(true);   // disable Nagle — avoids the classic small-write stall
    server.setContentLength(fileSize);
    server.send(200, "image/bmp", "");
    client.write(header, 54);

    const int ROWS_PER_CHUNK = 15;   // 15*720 = 10,800 bytes/chunk, 9 chunks for h=135
    static uint8_t chunkBuf[ROWS_PER_CHUNK * SCR_W * 3];

    // BMP stores rows bottom-to-top
    int y = h - 1;
    while (y >= 0) {
        int rowsThisChunk = min(ROWS_PER_CHUNK, y + 1);
        for (int r = 0; r < rowsThisChunk; r++) {
            uint16_t *row = buf + ((y - r) * w);
            uint8_t *out = chunkBuf + (r * rowBytes);
            for (int x = 0; x < w; x++) {
                uint16_t p = row[x];
                uint8_t rr = (uint8_t)(((p >> 11) & 0x1F) << 3);
                uint8_t g  = (uint8_t)(((p >> 5)  & 0x3F) << 2);
                uint8_t b  = (uint8_t)((p & 0x1F) << 3);
                out[x*3 + 0] = b;   // BMP pixel order is BGR
                out[x*3 + 1] = g;
                out[x*3 + 2] = rr;
            }
        }
        client.write(chunkBuf, rowsThisChunk * rowBytes);
        y -= rowsThisChunk;
    }
}

// ─── WiFi settings — on the device, never in source ─────────────────────
// netcfg (vendored from code/esp-netcfg, see its README): saved to the SD card
// first (/netcfg/radar.cfg), NVS as fallback, because apps started through the
// M5 Launcher share a small NVS that can be full. No wifi_secrets.h, no default
// network: an unset radar boots straight into the radar and the menu has WiFi.
#include "netcfg_cardputer.h"
netcfg::Field NET_FIELDS[] = {
    {"ssid", "WiFi name (SSID)",           netcfg::SSID,   "", true},
    {"pass", "WiFi password (blank=open)", netcfg::SECRET, "", false},
};
netcfg::Store net("radar", NET_FIELDS, sizeof(NET_FIELDS) / sizeof(NET_FIELDS[0]));
String g_ssid = "";        // mirrors of net.get(), refreshed by syncCreds()
String g_pass = "";

static void syncCreds() { g_ssid = net.get("ssid"); g_pass = net.get("pass"); }

// Builds before netcfg kept the creds in NVS namespace "wifi". Move them once so
// his already-flashed radar keeps its network without retyping; the old copy
// is wiped only after the new store confirms it holds them (save() reads back).
static void migrateLegacyWiFi() {
    if (net.provisioned()) return;
    Preferences p;
    if (!p.begin("wifi", true)) return;
    String s = p.getString("ssid", ""), pw = p.getString("pass", "");
    p.end();
    if (!s.length()) return;
    net.find("ssid")->val = s;
    net.find("pass")->val = pw;
    if (net.save()) { Preferences w; w.begin("wifi", false); w.clear(); w.end(); }
}
static void forgetWiFi() {
    net.clear();
    Preferences w; w.begin("wifi", false); w.clear(); w.end();
}

// Pure network now — boot() owns all status drawing (the old version drew
// "Connecting WiFi..." straight over the baud-lock line without clearing,
// which smeared the text).
void connectWiFi() {
    if (g_ssid.length() == 0) { wifiOK = false; return; }

    WiFi.persistent(false);        // before the first mode(): a full NVS makes begin() bail
    WiFi.mode(WIFI_STA);
    WiFi.begin(g_ssid.c_str(), g_pass.c_str());
    uint32_t start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < 8000) {
        delay(200);
    }
    wifiOK = (WiFi.status() == WL_CONNECTED);

    if (wifiOK) {
        // guard: connectWiFi() is re-callable from the menu now, and
        // WebServer::on() APPENDS — re-running it would stack duplicate
        // handlers for every route on each reconnect.
        static bool serverStarted = false;
        if (!serverStarted) {
            server.on("/", handleRoot);
            server.on("/screen.bmp", handleScreenBmp);
            server.begin();
            serverStarted = true;
        }
        Serial.print("Mirror at: http://");
        Serial.println(WiFi.localIP());
    } else {
        Serial.println("WiFi connect failed/timed out — running standalone.");
    }
}

// ─── Color Themes ────────────────────────────────────────────────────
struct Theme {
    const char *name;
    uint16_t primary, bg, grid, fov;
    uint16_t t1, t2, t3;
    uint16_t text, dim, alert;
};
static const Theme THEMES[] = {
    {"GREEN",  0x07E0,0x0000,0x0320,0x0120, 0x07E0,0x07FF,0xFFE0, 0x07E0,0x0360,0xF800},
    {"BLUE",   0x04DF,0x0000,0x0118,0x000C, 0x04DF,0x07FF,0xFE60, 0x04DF,0x0118,0xF800},
    {"AMBER",  0xFCA0,0x0000,0x4120,0x2080, 0xFCA0,0xFFE0,0xFE60, 0xFCA0,0x6180,0xF800},
    {"RED",    0xF800,0x0000,0x3000,0x1800, 0xF800,0xFCA0,0xFFE0, 0xF800,0x3000,0xFFE0},
};
#define THEME_COUNT 4

// ─── State ───────────────────────────────────────────────────────────
RD03D radar;
#define radarSerial Serial1   // v3.1 fix: was `HardwareSerial radarSerial(1)` — conflicted with ESP32-S3 core's own UART1 object

int  themeIdx    = 0;
bool beepEnabled = true;
int  brightness  = 80;   // 20-100, menu-adjustable

// Range spans 1-8m in 1m steps
const int RANGES[] = {1000, 2000, 3000, 4000, 5000, 6000, 7000, 8000};
#define RANGE_COUNT 8
int  rangeIdx = 7;   // default 8m

float sweepAngle = 0;
float heading    = 0;      // accumulated gyro Z heading (degrees)
bool  imuOK      = false;
uint32_t lastImuUs = 0;

enum Mode { MODE_BOOT, MODE_RADAR, MODE_MENU, MODE_DEBUG };
Mode mode = MODE_BOOT;
int  menuSel = 0;

// Menu items: 0=action, 1-8=values (adjust with ,//), 9-10=actions
const char *menuLabels[] = {
    "Sensor Re-init", "Color Theme", "Beep on Detect", "Brightness",
    "Range", "Hold (ms)", "Confirm (fr)", "Smooth (a)", "MinSpd (cm/s)",
    "WiFi Setup",
    "Back to Radar"
};
#define MENU_ITEMS 11

uint32_t lastDrawMs = 0;
uint32_t lastBeepMs = 0;
bool     helpActive = false;

// Experimental gate-sensitivity probe (debug view, 'g' key)
GateResult lastGateResult = GateResult::NO_RESPONSE;
bool       gateTestRan    = false;

const Theme& theme() { return THEMES[themeIdx]; }

// ─── Toast (range-toolkit pattern: fixed-width box, 2-line word wrap) ──
String   toastMsg;
uint16_t toastColor = 0xFFFF;
uint32_t toastUntil = 0;
void showToast(const String &m, uint16_t c, uint32_t ms = 1600) {
    toastMsg = m; toastColor = c; toastUntil = millis() + ms;
}

void drawToast() {
    if (millis() >= toastUntil) return;
    const int CPL = 34;
    String t = toastMsg;
    String l1 = t, l2 = "";
    if ((int)t.length() > CPL) {
        int cut = CPL;
        for (int i = CPL; i > 12; i--) if (t.charAt(i) == ' ') { cut = i; break; }
        l1 = t.substring(0, cut);
        l2 = t.substring(t.charAt(cut) == ' ' ? cut + 1 : cut);
        if ((int)l2.length() > CPL) l2 = l2.substring(0, CPL - 2) + "..";
    }
    int w = SCR_W - 8, x = 4;
    int h = l2.length() ? 28 : 18;
    int y = SCR_H - 12 - h;
    canvas.fillRoundRect(x, y, w, h, 3, 0x2104);
    canvas.drawRoundRect(x, y, w, h, 3, toastColor);
    canvas.setTextSize(1);
    canvas.setTextColor(toastColor);
    canvas.setCursor(x + (w - (int)l1.length() * 6) / 2, y + 5);
    canvas.print(l1);
    if (l2.length()) {
        canvas.setCursor(x + (w - (int)l2.length() * 6) / 2, y + 15);
        canvas.print(l2);
    }
}

// ─── Hold-to-repeat for ,// (from range-toolkit, incl. staleness guard) ─
struct AdjustRepeater {
    char activeKey = 0;
    uint32_t pressedAt = 0;
    uint32_t lastFireAt = 0;
    uint32_t lastPollAt = 0;

    int poll(bool decHeld, bool incHeld) {
        char key = decHeld ? ',' : (incHeld ? '/' : 0);
        uint32_t now = millis();
        if (key == 0) { activeKey = 0; return 0; }
        if (key == activeKey && now - lastPollAt > 150) activeKey = 0;
        lastPollAt = now;
        if (key != activeKey) {
            activeKey = key;
            pressedAt = now;
            lastFireAt = now;
            return (key == ',') ? -1 : 1;
        }
        const uint32_t INITIAL_DELAY = 400;
        uint32_t held = now - pressedAt;
        if (held < INITIAL_DELAY) return 0;
        uint32_t accelMs = held - INITIAL_DELAY;
        if (accelMs > 1500) accelMs = 1500;
        uint32_t interval = 220 - (uint32_t)((170.0f * accelMs) / 1500.0f);
        if (interval < 50) interval = 50;
        if (now - lastFireAt >= interval) {
            lastFireAt = now;
            return (key == ',') ? -1 : 1;
        }
        return 0;
    }
};
AdjustRepeater adjRepeater;

// ─── Target history (trails + new-contact echo) ─────────────────────────
// Tiny fixed arrays — no PSRAM on this board, keep allocations near zero.
#define TRAIL_LEN 6
struct Trail {
    float    angle[TRAIL_LEN];
    float    dist[TRAIL_LEN];
    uint32_t ms[TRAIL_LEN];
    int      idx;
};
Trail    trails[RD03D_MAX_TARGETS] = {};
uint32_t lastTrailMs = 0;
bool     prevValid[RD03D_MAX_TARGETS] = {};
uint32_t echoStart[RD03D_MAX_TARGETS] = {};

void trackTargets() {
    uint32_t now = millis();
    for (int i = 0; i < RD03D_MAX_TARGETS; i++) {
        bool v = radar.targets[i].valid;
        if (v && !prevValid[i]) echoStart[i] = now;   // new contact — ping
        prevValid[i] = v;
    }
    if (now - lastTrailMs < 250) return;
    lastTrailMs = now;
    for (int i = 0; i < RD03D_MAX_TARGETS; i++) {
        RadarTarget &tg = radar.targets[i];
        if (!tg.valid || !tg.fresh) continue;   // don't lay trail while held (position frozen)
        Trail &tr = trails[i];
        tr.angle[tr.idx] = tg.angle;
        tr.dist[tr.idx]  = tg.distance;
        tr.ms[tr.idx]    = now;
        tr.idx = (tr.idx + 1) % TRAIL_LEN;
    }
}

// ─── Beep (moved out of drawTargets — alerts sound in every mode now) ───
void updateBeep() {
    if (!beepEnabled || radar.activeCount() == 0) return;
    bool anyClose = false;
    for (int i = 0; i < RD03D_MAX_TARGETS; i++)
        if (radar.targets[i].valid && radar.targets[i].distance < 500) anyClose = true;
    uint32_t interval = anyClose ? 350 : 700;   // closer = more urgent
    if (millis() - lastBeepMs > interval) {
        M5Cardputer.Speaker.tone(anyClose ? 3000 : 1500, anyClose ? 80 : 30);
        lastBeepMs = millis();
    }
}

// ─── IMU (via M5Unified — NO raw Wire access) ───────────────────────

void initIMU() {
    imuOK = M5.Imu.isEnabled();
    lastImuUs = micros();
}

void updateHeading() {
    if (!imuOK) return;

    auto imuData = M5.Imu.getImuData();
    float gz = imuData.gyro.z;  // degrees/sec from M5Unified

    uint32_t now = micros();
    float dt = (now - lastImuUs) / 1000000.0f;
    lastImuUs = now;

    if (dt > 0.5f) return;  // skip if too much time elapsed

    // SIGN FLIPPED 2026-06-21 (was `heading += gz * dt`) — real-world
    // testing showed the gyro Z-axis sign convention was opposite what the
    // (angle - heading) rotation math elsewhere assumes. Flipping it here
    // keeps every downstream use (FOV wedge, sweep, targets) consistent.
    if (fabsf(gz) > 3.0f) {
        heading -= gz * dt;
        while (heading >= 360.0f) heading -= 360.0f;
        while (heading < 0.0f) heading += 360.0f;
    }
}

// ─── Drawing (compose into `canvas` ONLY — drawCurrent() pushes once) ───

void polarToScreen(float angleDeg, float distMm, int maxR,
                   int &sx, int &sy) {
    float norm = constrain(distMm / (float)maxR, 0.0f, 1.0f);
    float r = norm * RADAR_R;
    float adj = (angleDeg - heading) * DEG_TO_RAD;
    sx = RADAR_CX + (int)(sinf(adj) * r);
    sy = RADAR_CY - (int)(cosf(adj) * r);
}

void drawBattery(int xRight, int y) {
    int batt = M5.Power.getBatteryLevel();
    if (batt < 0) return;
    char bs[6];
    snprintf(bs, sizeof(bs), "%d%%", batt);
    canvas.setTextSize(1);
    canvas.setTextColor(batt < 20 ? theme().alert : theme().dim);
    canvas.setCursor(xRight - (int)strlen(bs) * 6, y);
    canvas.print(bs);
}

void drawRadarFrame() {
    const Theme &t = theme();
    for (int i = 1; i <= 4; i++)
        canvas.drawCircle(RADAR_CX, RADAR_CY, RADAR_R*i/4, t.grid);
    canvas.drawCircle(RADAR_CX, RADAR_CY, RADAR_R, t.primary);
    for (int i = -RADAR_R; i <= RADAR_R; i += 2) {
        canvas.drawPixel(RADAR_CX + i, RADAR_CY, t.grid);
        canvas.drawPixel(RADAR_CX, RADAR_CY + i, t.grid);
    }
    // FOV wedge (rotates with heading — wedge center IS device-forward)
    for (int edge = -1; edge <= 1; edge += 2) {
        float a = (edge * 60.0f - heading) * DEG_TO_RAD;
        int ex = RADAR_CX + (int)(sinf(a) * RADAR_R);
        int ey = RADAR_CY - (int)(cosf(a) * RADAR_R);
        canvas.drawLine(RADAR_CX, RADAR_CY, ex, ey, t.fov);
    }
    // device-forward marker: small triangle on the ring at the boresight
    {
        float fa = -heading * DEG_TO_RAD;
        int tx = RADAR_CX + (int)(sinf(fa) * RADAR_R);
        int ty = RADAR_CY - (int)(cosf(fa) * RADAR_R);
        int x1 = RADAR_CX + (int)(sinf(fa - 0.12f) * (RADAR_R - 7));
        int y1 = RADAR_CY - (int)(cosf(fa - 0.12f) * (RADAR_R - 7));
        int x2 = RADAR_CX + (int)(sinf(fa + 0.12f) * (RADAR_R - 7));
        int y2 = RADAR_CY - (int)(cosf(fa + 0.12f) * (RADAR_R - 7));
        canvas.fillTriangle(tx, ty, x1, y1, x2, y2, t.text);
    }
    // outer-ring range label
    canvas.setTextSize(1);
    canvas.setTextColor(t.dim);
    canvas.setCursor(RADAR_CX + RADAR_R - 13, RADAR_CY + 4);
    canvas.printf("%dm", RANGES[rangeIdx] / 1000);

    canvas.fillCircle(RADAR_CX, RADAR_CY, 2, t.primary);
}

void drawSweep() {
    const Theme &t = theme();
    // trailing lines first (dimmest at the back), main line on top
    // short comet tail (3) not a wide fan (7) — less rotating clutter
    for (int i = 3; i >= 1; i--) {
        float tr = ((sweepAngle - i * 4.0f) - heading) * DEG_TO_RAD;
        int tx = RADAR_CX + (int)(sinf(tr) * RADAR_R);
        int ty = RADAR_CY - (int)(cosf(tr) * RADAR_R);
        canvas.drawLine(RADAR_CX, RADAR_CY, tx, ty, dim565(t.primary, 1.0f - i * 0.13f));
    }
    float rad = (sweepAngle - heading) * DEG_TO_RAD;
    int ex = RADAR_CX + (int)(sinf(rad) * RADAR_R);
    int ey = RADAR_CY - (int)(cosf(rad) * RADAR_R);
    canvas.drawLine(RADAR_CX, RADAR_CY, ex, ey, t.primary);
    sweepAngle += 3.0f;
    if (sweepAngle >= 360.0f) sweepAngle -= 360.0f;
}

void drawTargets() {
    const Theme &t = theme();
    uint16_t cols[] = {t.t1, t.t2, t.t3};
    int maxR = RANGES[rangeIdx];
    uint32_t now = millis();

    // trails under everything else
    for (int i = 0; i < RD03D_MAX_TARGETS; i++) {
        if (!radar.targets[i].valid) continue;
        Trail &tr = trails[i];
        for (int p = 0; p < TRAIL_LEN; p++) {
            if (tr.ms[p] == 0) continue;
            uint32_t age = now - tr.ms[p];
            if (age > 2500) continue;
            int sx, sy;
            polarToScreen(tr.angle[p], tr.dist[p], maxR, sx, sy);
            int dx = sx - RADAR_CX, dy = sy - RADAR_CY;
            if (dx*dx + dy*dy > RADAR_R*RADAR_R) continue;
            // whisper, not a contact: single dim pixel so trails read as a
            // motion tail behind the ONE real dot, not a field of fake bogeys
            uint16_t c = dim565(cols[i], 0.35f * (1.0f - age / 2500.0f));
            canvas.drawPixel(sx, sy, c);
        }
    }

    for (int i = 0; i < RD03D_MAX_TARGETS; i++) {
        RadarTarget &tgt = radar.targets[i];
        if (!tgt.valid) continue;
        int sx, sy;
        polarToScreen(tgt.angle, tgt.distance, maxR, sx, sy);
        int dx = sx - RADAR_CX, dy = sy - RADAR_CY;
        if (dx*dx + dy*dy > RADAR_R*RADAR_R) continue;

        uint16_t col = cols[i];
        if (tgt.distance < 500) col = t.alert;
        if (!tgt.fresh) col = dim565(col, 0.55f);   // dim while held

        // new-contact echo ping — expanding, fading ring for ~600ms
        uint32_t echoAge = now - echoStart[i];
        if (echoStart[i] != 0 && echoAge < 600) {
            int er = 6 + (int)((echoAge * 12) / 600);   // 6 → 18px
            canvas.drawCircle(sx, sy, er, dim565(col, 1.0f - echoAge / 600.0f));
        }

        int bR = (tgt.distance < 2000) ? 4 : 3;
        canvas.fillCircle(sx, sy, bR, col);
        canvas.drawCircle(sx, sy, bR + 1, col);

        if (abs(tgt.speed) > 5) {
            float sRad = (tgt.angle - heading) * DEG_TO_RAD;
            int vLen = constrain(abs(tgt.speed) / 10, 2, 12);
            int sign = (tgt.speed > 0) ? -1 : 1;
            canvas.drawLine(sx, sy,
                sx + (int)(sinf(sRad)*vLen*sign),
                sy - (int)(cosf(sRad)*vLen*sign), col);
        }
    }
}

void drawInfoPanel() {
    const Theme &t = theme();
    canvas.fillRect(INFO_X - 2, 0, SCR_W - (INFO_X - 2), SCR_H, t.bg);
    canvas.drawFastVLine(INFO_X - 2, 0, SCR_H, t.grid);

    canvas.setTextSize(1);
    canvas.setTextColor(t.primary);
    canvas.setCursor(INFO_X + 2, 2);
    canvas.print("RD-03D");
    drawBattery(SCR_W - 2, 2);

    canvas.setTextColor(t.dim);
    canvas.setCursor(INFO_X + 2, 13);
    canvas.printf("%dm %03.0f%c", RANGES[rangeIdx]/1000, heading, 0xF8);
    if (wifiOK) {
        canvas.setTextColor(t.text);
        canvas.setCursor(SCR_W - 8, 13);
        canvas.print("W");
    }
    canvas.drawFastHLine(INFO_X, 23, SCR_W - INFO_X, t.grid);

    uint16_t cols[] = {t.t1, t.t2, t.t3};
    int yPos = 28;
    for (int i = 0; i < 3; i++) {
        RadarTarget &tgt = radar.targets[i];
        canvas.fillRect(INFO_X + 2, yPos + 1, 5, 5, tgt.valid ? cols[i] : dim565(cols[i], 0.3f));
        canvas.setCursor(INFO_X + 10, yPos);
        if (tgt.valid) {
            canvas.setTextColor(cols[i]);
            // '~' marks a held target (no fresh hit, showing last known pos)
            canvas.printf("%.1fm%s", tgt.distance / 1000.0f, tgt.fresh ? "" : "~");
            canvas.setCursor(INFO_X + 10, yPos + 10);
            canvas.setTextColor(dim565(cols[i], 0.6f));
            canvas.printf("%+.0f%c %+dcm", tgt.angle, 0xF8, tgt.speed);
        } else {
            canvas.setTextColor(t.dim);
            canvas.print("---");
        }
        yPos += 26;
    }

    canvas.drawFastHLine(INFO_X, 108, SCR_W - INFO_X, t.grid);
    canvas.setCursor(INFO_X + 2, 112);
    if (!radar.connected) {
        canvas.setTextColor(t.alert);
        canvas.printf("NO LINK %lu", radar.bytesTotal);
    } else {
        canvas.setTextColor(t.dim);
        canvas.printf("F:%lu", radar.framesOK % 100000);
        if (beepEnabled) { canvas.setCursor(SCR_W - 20, 112); canvas.print("S"); }
    }
    canvas.setTextColor(t.dim);
    canvas.setCursor(INFO_X + 2, 124);   // was y=133 — clipped to ~2 visible px on a 135px screen
    canvas.print("m:menu 0:help");
}

void drawRadarView() {
    const Theme &t = theme();
    canvas.fillRect(0, 0, INFO_X - 2, SCR_H, t.bg);
    drawRadarFrame();
    drawSweep();
    drawTargets();
    drawInfoPanel();

    // proximity alert: pulse a border around the scope while anything <0.5m
    bool anyClose = false;
    for (int i = 0; i < RD03D_MAX_TARGETS; i++)
        if (radar.targets[i].valid && radar.targets[i].distance < 500) anyClose = true;
    if (anyClose && (millis() / 150) % 2 == 0) {
        canvas.drawRect(0, 0, INFO_X - 2, SCR_H, t.alert);
        canvas.drawRect(1, 1, INFO_X - 4, SCR_H - 2, t.alert);
    }
}

// ─── Menu ────────────────────────────────────────────────────────────
// ;/. move selection, ,// adjust (hold to repeat), Enter runs actions,
// ESC/h/m back to radar.

void drawMiniBar(int x, int y, int w, float frac, bool sel) {
    const Theme &t = theme();
    canvas.fillRect(x, y, w, 3, dim565(t.grid, 0.6f));
    int fw = (int)(w * constrain(frac, 0.0f, 1.0f));
    if (fw > 0) canvas.fillRect(x, y, fw, 3, sel ? t.primary : t.dim);
}

void drawMenu() {
    const Theme &t = theme();
    canvas.fillScreen(t.bg);

    canvas.fillRect(0, 0, SCR_W, 15, dim565(t.grid, 0.8f));
    canvas.setTextSize(1);
    canvas.setTextColor(t.primary);
    canvas.setCursor(6, 4);
    canvas.print("SETTINGS");
    drawBattery(SCR_W - 4, 4);

    int yPos = 20;
    // 11 rows now: at rowH 10 the last row landed at y=120 and its 8px glyphs
    // ran into the ";. nav" footer at SCR_H-9=126. 9px fits 11 rows to y=118.
    const int rowH = 9;
    for (int i = 0; i < MENU_ITEMS; i++) {
        bool sel = (i == menuSel);
        if (sel) canvas.fillRect(0, yPos - 1, SCR_W, rowH, t.grid);
        canvas.setTextColor(sel ? t.primary : t.dim);
        canvas.setCursor(6, yPos);
        canvas.print(menuLabels[i]);

        // slider bars for numeric items
        float frac = -1.0f;
        switch (i) {
            case 3: frac = (brightness - 20) / 80.0f; break;
            case 4: frac = rangeIdx / (float)(RANGE_COUNT - 1); break;
            case 5: frac = (radar.holdMs - 500) / 4500.0f; break;
            case 6: frac = (radar.confirmNeeded - 1) / 4.0f; break;
            case 7: frac = (radar.smoothAlpha - 0.1f) / 0.9f; break;
            case 8: frac = radar.minSpeedCmS / 50.0f; break;
        }
        if (frac >= 0.0f) drawMiniBar(118, yPos + 3, 42, frac, sel);

        canvas.setCursor(168, yPos);
        canvas.setTextColor(sel ? t.text : t.dim);
        switch (i) {
            case 0: canvas.printf("@%lu", radar.activeBaud); break;
            case 1: canvas.print(t.name); break;
            case 2: canvas.print(beepEnabled ? "ON" : "OFF"); break;
            case 3: canvas.printf("%d%%", brightness); break;
            case 4: canvas.printf("%dm", RANGES[rangeIdx]/1000); break;
            case 5: canvas.printf("%dms", radar.holdMs); break;
            case 6: canvas.printf("%d", radar.confirmNeeded); break;
            case 7: canvas.printf("%.1f", radar.smoothAlpha); break;
            case 8: canvas.printf("%dcm/s", radar.minSpeedCmS); break;
            case 9: {
                // value column is x=168..240 = 72px = 12 chars at 6px/char
                String ss = g_ssid.length() ? g_ssid : String("(none)");
                if (ss.length() > 11) ss = ss.substring(0, 10) + "~";
                canvas.print(ss);
                break;
            }
        }
        yPos += rowH;
    }
    canvas.setTextColor(t.dim);
    canvas.setCursor(4, SCR_H - 9);
    canvas.print(";. nav  ,/ adjust  ENT run  ESC back");   // was "[,/.]adj" — wrong keys
}

// Re-enter WiFi credentials from the settings menu, then reconnect.
// Blocking modal with its own pushSprite per frame — allowed for the same
// reason the boot flow is: it takes the screen over completely and is not
// part of the recurring draw loop.
void wifiSetupFromMenu() {
    const Theme &t = theme();
    netcfg::theme().accent = t.primary;
    if (!netcfg::menu(net, canvas, "WIFI  (saved to device)")) {   // nothing saved
        showToast(g_ssid.length() ? "WiFi unchanged" : "No WiFi saved - standalone",
                  g_ssid.length() ? t.dim : t.alert, 1800);
        return;
    }
    syncCreds();
    if (!g_ssid.length()) { showToast("No WiFi saved - standalone", t.alert, 1800); return; }
    // one-off frame; the connect below blocks for up to 8 s
    canvas.fillScreen(t.bg);
    canvas.setTextSize(1);
    canvas.setTextColor(t.primary);
    canvas.setCursor(12, 60);
    canvas.print("Connecting to ");
    canvas.print(g_ssid.length() > 18 ? g_ssid.substring(0, 17) + "~" : g_ssid);
    canvas.print("...");
    canvas.pushSprite(0, 0);

    WiFi.disconnect(true);
    delay(100);
    connectWiFi();                             // re-registers routes only once
    if (wifiOK) showToast("WiFi OK  " + WiFi.localIP().toString(), t.primary, 3500);
    else        showToast("Connect failed - creds saved", t.alert, 2800);
}

void menuAction() {
    const Theme &t = theme();
    switch (menuSel) {
        case 0: {
            // blocking one-off frame (allowed — not in the recurring loop)
            canvas.fillScreen(t.bg);
            canvas.setTextSize(2);
            canvas.setTextColor(t.primary);
            canvas.setCursor(20, 55);
            canvas.print("RE-INIT...");
            canvas.pushSprite(0, 0);
            radar.reset();
            bool found = radar.autoDetectBaud(3000);
            if (found) radar.enableMultiTarget();
            canvas.setTextSize(1);
            showToast(found ? "Radar locked @ " + String(radar.activeBaud) + " baud"
                            : "No radar data - check wiring/power",
                      found ? t.primary : t.alert, 2500);
            break;   // stay in menu — toast reports the result
        }
        case 9:               // WiFi Setup
            wifiSetupFromMenu();
            break;              // stay in the menu — toast reports the result
        case MENU_ITEMS - 1:  // Back to Radar
            mode = MODE_RADAR;
            break;
        default:
            break;  // value items: use ,// to adjust
    }
}

// repeat=true when fired by hold-to-repeat — toggles (theme/beep) only
// respond to the initial press so holding doesn't strobe them.
void menuAdjust(int dir, bool repeat) {
    switch (menuSel) {
        case 1:
            if (repeat) break;
            themeIdx = ((themeIdx + dir) % THEME_COUNT + THEME_COUNT) % THEME_COUNT;
            break;
        case 2:
            if (repeat) break;
            beepEnabled = !beepEnabled;
            if (beepEnabled) M5Cardputer.Speaker.tone(1000, 30);
            break;
        case 3:
            brightness = constrain(brightness + dir * 10, 20, 100);
            M5Cardputer.Display.setBrightness(brightness);
            break;
        case 4:
            rangeIdx = constrain(rangeIdx + dir, 0, RANGE_COUNT - 1);
            break;
        case 5:
            radar.holdMs = (uint16_t)constrain((int)radar.holdMs + dir * 250, 500, 5000);
            break;
        case 6:
            radar.confirmNeeded = (uint8_t)constrain((int)radar.confirmNeeded + dir, 1, 5);
            break;
        case 7:
            radar.smoothAlpha = constrain(radar.smoothAlpha + dir * 0.1f, 0.1f, 1.0f);
            break;
        case 8:
            radar.minSpeedCmS = (uint16_t)constrain((int)radar.minSpeedCmS + dir * 5, 0, 50);
            break;
    }
}

void handleAdjustRepeat() {
    if (mode != MODE_MENU || helpActive) { adjRepeater.activeKey = 0; return; }
    auto state = M5Cardputer.Keyboard.keysState();
    bool decHeld = false, incHeld = false;
    for (auto key : state.word) {
        if (key == ',') decHeld = true;
        if (key == '/') incHeld = true;
    }
    int dir = adjRepeater.poll(decHeld, incHeld);
    if (dir == 0) return;
    bool repeat = (adjRepeater.lastFireAt != adjRepeater.pressedAt);
    menuAdjust(dir, repeat);
}

// ─── Debug View ──────────────────────────────────────────────────────
void drawDebug() {
    canvas.fillScreen(TFT_BLACK);
    canvas.setTextSize(1);
    canvas.setTextColor(TFT_GREEN);

    canvas.setCursor(4, 4);
    canvas.print("=== RADAR DEBUG ===");
    drawBattery(SCR_W - 4, 4);

    canvas.setCursor(4, 16);
    canvas.printf("Baud: %lu  RX:G%d TX:G%d", radar.activeBaud, RADAR_RX_PIN, RADAR_TX_PIN);

    canvas.setCursor(4, 28);
    canvas.printf("Bytes: %lu  OK: %lu  Bad: %lu", radar.bytesTotal, radar.framesOK, radar.framesBad);

    canvas.setCursor(4, 40);
    canvas.printf("Connected: %s  Targets: %d", radar.connected ? "YES" : "NO", radar.activeCount());

    canvas.setCursor(4, 52);
    canvas.setTextColor(TFT_CYAN);
    canvas.printf("IMU: %s  Heading: %.0f", imuOK ? "OK" : "NONE", heading);

    canvas.setCursor(4, 64);
    canvas.setTextColor(TFT_MAGENTA);
    canvas.printf("Hold:%dms Conf:%d Sm:%.1f MinSpd:%d",
        radar.holdMs, radar.confirmNeeded, radar.smoothAlpha, radar.minSpeedCmS);

    canvas.setCursor(4, 76);
    canvas.setTextColor(TFT_YELLOW);
    canvas.printf("Board: %d  Heap: %lu", (int)M5.getBoard(), (unsigned long)ESP.getFreeHeap());

    canvas.setCursor(4, 88);
    canvas.setTextColor(wifiOK ? TFT_GREEN : TFT_DARKGREY);
    if (wifiOK) canvas.printf("WiFi: %s", WiFi.localIP().toString().c_str());
    else        canvas.print("WiFi: off");

    if (radar.activeCount() > 0) {
        canvas.setCursor(4, 100);
        canvas.setTextColor(TFT_WHITE);
        RadarTarget &t0 = radar.targets[0];
        canvas.printf("T1: X=%d Y=%d D=%.0f A=%.0f S=%d Fr=%s",
            t0.x, t0.y, t0.distance, t0.angle, t0.speed, t0.fresh ? "Y" : "held");
    }

    canvas.setCursor(4, 112);
    canvas.setTextColor(TFT_ORANGE);
    if (gateTestRan) {
        const char *resStr =
            (lastGateResult == GateResult::ACK_OK)   ? "ACK_OK"   :
            (lastGateResult == GateResult::ACK_FAIL) ? "ACK_FAIL" : "NO_RESP";
        canvas.printf("[g]Gate0Hi=50(exp): %s rep=%04X st=%d",
            resStr, radar.lastAckReply, radar.lastAckStatus);
    } else {
        canvas.print("[g] test gate cmd (settled: no response)");
    }

    canvas.setTextColor(TFT_DARKGREY);
    canvas.setCursor(4, SCR_H - 10);
    canvas.print("[d/ESC]back [g]gate [h]dump1 [j]dump2");
}

// ─── Help overlay ────────────────────────────────────────────────────
void drawHelp() {
    const Theme &t = theme();
    canvas.fillRoundRect(4, 2, SCR_W - 8, SCR_H - 4, 4, 0x10A2);
    canvas.drawRoundRect(4, 2, SCR_W - 8, SCR_H - 4, 4, t.primary);
    canvas.setTextSize(1);
    // every description <= 29 chars: text starts x=48, box inner edge ~230
    struct { const char *k, *d; } rows[] = {
        {"m/d",   "menu (WiFi setup) / debug"},
        {"r",     "reset heading to 0"},
        {"+ -",   "cycle range 1-8m"},
        {";/.",   "menu: move selection"},
        {",//",   "menu: adjust (hold=repeat)"},
        {"ENT",   "menu: run selected action"},
        {"ESC/h", "back out of menu"},
        {"g h j", "debug: gate probe + dumps"},
    };
    canvas.setTextColor(t.primary);
    canvas.setCursor(12, 8);
    canvas.print("KEYS");
    canvas.setTextColor(t.dim);
    canvas.setCursor(160, 8);
    canvas.print("[0] help");
    for (int i = 0; i < 8; i++) {
        int y = 22 + i * 12;
        canvas.setTextColor(t.text);
        canvas.setCursor(12, y);
        canvas.print(rows[i].k);
        canvas.setTextColor(t.dim);
        canvas.setCursor(48, y);
        canvas.print(rows[i].d);
    }
    canvas.setTextColor(t.dim);
    canvas.setCursor(60, SCR_H - 14);
    canvas.print("press any key to close");
}

// ─── Draw dispatch — ONE pushSprite per frame, overlays composited ──────
void drawCurrent() {
    switch (mode) {
        case MODE_RADAR: drawRadarView(); break;
        case MODE_MENU:  drawMenu();      break;
        case MODE_DEBUG: drawDebug();     break;
        default: break;
    }
    if (helpActive) drawHelp();
    else if (millis() < toastUntil) drawToast();
    canvas.pushSprite(0, 0);
}

// ─── Keyboard ────────────────────────────────────────────────────────
void handleKeys() {
    if (!M5Cardputer.Keyboard.isChange() || !M5Cardputer.Keyboard.isPressed())
        return;

    Keyboard_Class::KeysState state = M5Cardputer.Keyboard.keysState();

    if (helpActive) { helpActive = false; return; }   // any key closes help

    bool esc = false, enter = state.enter;
    for (auto key : state.hid_keys) {
        if (key == 0x28) enter = true;
        if (key == 0x29 || key == 0x35) esc = true;   // 0x35 = this keyboard's real ESC
    }

    for (auto key : state.word) {
        if (key == '0') { helpActive = true; return; }
        if (mode == MODE_MENU) {
            switch (key) {
                case ';': menuSel = (menuSel-1+MENU_ITEMS) % MENU_ITEMS; break;
                case '.': menuSel = (menuSel+1) % MENU_ITEMS; break;
                // ,// handled by handleAdjustRepeat() — hold to repeat
                case 'm': case 'M': case 'h': case 'H': mode = MODE_RADAR; break;
            }
        } else if (mode == MODE_RADAR) {
            switch (key) {
                case 'm': case 'M': mode = MODE_MENU; menuSel = 0; break;
                case 'd': case 'D': mode = MODE_DEBUG; break;
                case 'r': case 'R':
                    heading = 0;
                    showToast("Heading reset", theme().text);
                    break;
                case '+': case '=':
                    rangeIdx = min(rangeIdx+1, RANGE_COUNT-1);
                    showToast("Range " + String(RANGES[rangeIdx]/1000) + "m", theme().text, 1000);
                    break;
                case '-': case '_':
                    rangeIdx = max(rangeIdx-1, 0);
                    showToast("Range " + String(RANGES[rangeIdx]/1000) + "m", theme().text, 1000);
                    break;
            }
        } else if (mode == MODE_DEBUG) {
            if (key == 'd' || key == 'D' || key == 'm') mode = MODE_RADAR;
            if (key == 'r' || key == 'R') heading = 0;
            if (key == 'g' || key == 'G') {
                // interim frame — the probe blocks ~0.5-0.6s (one-off, allowed)
                canvas.fillRect(0, 112, SCR_W, 11, TFT_BLACK);
                canvas.setCursor(4, 112);
                canvas.setTextColor(TFT_YELLOW);
                canvas.print("Testing gate cmd...");
                canvas.pushSprite(0, 0);
                lastGateResult = radar.setGateThreshold(0, true, 50);
                gateTestRan = true;
            }
            if (key == 'h' || key == 'H') {
                canvas.fillRect(0, 112, SCR_W, 11, TFT_BLACK);
                canvas.setCursor(4, 112);
                canvas.setTextColor(TFT_CYAN);
                canvas.print("Dumping to Serial...");
                canvas.pushSprite(0, 0);
                radar.debugDumpCommandModeResponse(500);
                showToast("Dump done - check Serial Monitor", TFT_CYAN, 2000);
            }
            if (key == 'j' || key == 'J') {
                canvas.fillRect(0, 112, SCR_W, 11, TFT_BLACK);
                canvas.setCursor(4, 112);
                canvas.setTextColor(TFT_CYAN);
                canvas.print("Dumping gate cmd to Serial...");
                canvas.pushSprite(0, 0);
                radar.debugDumpGateCommandResponse(0, true, 50, 500);
                showToast("Dump done - check Serial Monitor", TFT_CYAN, 2000);
            }
        }
    }

    if (enter && mode == MODE_MENU) menuAction();
    if (esc && (mode == MODE_MENU || mode == MODE_DEBUG)) mode = MODE_RADAR;
}

// ─── Boot ────────────────────────────────────────────────────────────
// One-off immediate frames (not in the recurring draw loop) — each status
// line gets its own row + a fillRect before rewrite, so nothing smears.
static void bootLine(int y, uint16_t color, const char *fmt, ...) {
    canvas.fillRect(0, y, SCR_W, 12, TFT_BLACK);
    canvas.setTextSize(1);
    canvas.setTextColor(color);
    canvas.setCursor(10, y);
    char buf[64];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    canvas.print(buf);
    canvas.pushSprite(0, 0);
}

void boot() {
    canvas.fillScreen(TFT_BLACK);
    canvas.setTextSize(2);
    canvas.setTextColor(0x07E0);
    canvas.setCursor(10, 6);
    canvas.print("RD-03D RADAR");
    canvas.setTextSize(1);
    canvas.setTextColor(0x07FF);
    canvas.setCursor(10, 26);
    canvas.print("People & Various Beasts v4.0");
    canvas.pushSprite(0, 0);

    initIMU();
    bootLine(44, imuOK ? 0x07E0 : 0xFFE0, imuOK ? "IMU: BMI270 OK" : "IMU: not detected");
    bootLine(56, 0x4208, "UART RX:G%d TX:G%d  Board:%d", RADAR_RX_PIN, RADAR_TX_PIN, (int)M5.getBoard());

    bootLine(68, TFT_WHITE, "Baud: detecting...");
    radar.begin(radarSerial, RADAR_RX_PIN, RADAR_TX_PIN);
    bool found = radar.autoDetectBaud(3000);
    if (found) {
        bootLine(68, 0x07E0, "Baud: %lu LOCKED", radar.activeBaud);
        radar.enableMultiTarget();
    } else if (radar.activeBaud > 0) {
        bootLine(68, 0xFFE0, "Baud: bytes@%lu, no frames", radar.activeBaud);
    } else {
        bootLine(68, 0xF800, "NO DATA - check wiring / swap RX-TX");
    }

    // WiFi settings come from the SD card / NVS (netcfg). Hold [del] at boot to
    // forget them; set or change them any time from [m] menu > WiFi.
    M5Cardputer.update();
    bool wifiForget = false;
    { auto st = M5Cardputer.Keyboard.keysState(); if (st.del) wifiForget = true; }
    if (netcfg::beginSd()) net.useFile(SD, "/netcfg/radar.cfg");
    net.load();
    if (wifiForget) forgetWiFi(); else migrateLegacyWiFi();
    syncCreds();

    bootLine(80, 0x07FF, "WiFi: connecting...");
    connectWiFi();
    if (wifiOK) bootLine(80, 0x07FF, "Mirror: %s", WiFi.localIP().toString().c_str());
    else        bootLine(80, 0x4208, net.provisioned() ? "Mirror: off (no WiFi)"
                                                       : "Mirror: off - menu > WiFi");

    bootLine(120, 0x4208, "[m]menu [d]debug [0]help");
    delay(2000);
}

// ─── Setup ───────────────────────────────────────────────────────────
void setup() {
    Serial.begin(115200);

    auto cfg = M5.config();
    M5Cardputer.begin(cfg, true);  // true = enable keyboard

    M5Cardputer.Display.setRotation(1);
    M5Cardputer.Display.setBrightness(brightness);

    // Canvas first, before WiFi — drawing is core functionality, the
    // mirror is not, so it gets first claim on free heap.
    canvas.setColorDepth(16);
    if (!canvas.createSprite(SCR_W, SCR_H)) {
        Serial.println("FATAL: canvas.createSprite() failed — out of memory");
    }
    canvas.setTextWrap(false);   // overflow clips cleanly instead of wrap-smearing other rows
    Serial.printf("Free heap after canvas: %lu\n", (unsigned long)ESP.getFreeHeap());

    M5Cardputer.Speaker.setVolume(128);
    M5Cardputer.Speaker.tone(800, 100);

    boot();
    Serial.printf("Free heap after boot (incl. WiFi if connected): %lu\n", (unsigned long)ESP.getFreeHeap());
    mode = MODE_RADAR;
}

// ─── Loop ────────────────────────────────────────────────────────────
void loop() {
    // 1. Update M5 (keyboard, buttons, etc) — MUST be called every loop
    M5Cardputer.update();

    // 2. Serve any pending HTTP request (mirror) — blocks briefly while
    //    actively streaming a frame, otherwise returns immediately
    if (wifiOK) server.handleClient();

    // 3. Radar UART (rate-limited, won't starve loop)
    radar.update();

    // 4. IMU heading
    if (imuOK) updateHeading();

    // 5. Keyboard (events) + hold-to-repeat polling
    handleKeys();
    handleAdjustRepeat();

    // 6. Target bookkeeping (trails, new-contact echoes) + audio alerts —
    //    these run regardless of which view is showing
    trackTargets();
    updateBeep();

    // 7. Draw at ~20fps — single dispatcher, one pushSprite per frame
    if (millis() - lastDrawMs >= 50) {
        lastDrawMs = millis();
        drawCurrent();
    }
}
