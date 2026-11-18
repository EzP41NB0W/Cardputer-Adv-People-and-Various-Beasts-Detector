// netcfg Cardputer front-end: a "Connection" menu you open any time with a key,
// typed on the Cardputer keyboard. Generalised from klipputer v1.4's entry UI.
// No first-boot wizard, by his call (2026-11-10): "doesn't need to be a
// wizard, just make it a menu that u can open any time". An unconfigured
// device boots straight into its app and says which key opens the menu.
//
// Everything here is BLOCKING and owns its own pushSprite per frame. That is
// allowed by the cardputer-firmware-conventions skill because it is not part
// of the recurring draw loop: the caller's loop() is paused while it runs, so
// no overlay can be lost between two pushes.
//
// Typical use:
//   setup():  net.load();
//   loop():   if (key == 'n' && netcfg::menu(net, canvas, "CONNECTION")) reconnect();
//   UI:       if (!net.provisioned()) show "press [n] to set up WiFi".
#pragma once
#include <M5Cardputer.h>
#include <WiFi.h>
#include <SPI.h>
#include <SD.h>
#include <vector>
#include "netcfg.h"

namespace netcfg {

struct Theme {   // defaults match the klipputer/joegrow palette
    uint16_t bg = TFT_BLACK, accent = 0x07E0, text = 0xCE79, dim = 0x8410,
             faint = 0x4208, border = 0x39C7, panel = 0x10A2, err = 0xF800;
};
inline Theme &theme() { static Theme t; return t; }

// Mount the Cardputer's microSD (CS 12, MOSI 14, SCK 40, MISO 39) so the
// store can live on the card: net.useFile(SD, "/netcfg/<fw>.cfg"). Returns
// false with no card; the store then falls back to NVS on its own.
inline bool beginSd() {
    SPI.begin(40, 39, 14, 12);
    return SD.begin(12, SPI, 25000000);
}

enum KeyEv { K_NONE, K_ENTER, K_ESC, K_TAB };

// One keyboard poll. Appends typed chars to buf (if non-null) honouring the
// house rules: fn combos never type (fn leaves the base char in .word), ESC is
// HID 0x35 on this keyboard (0x29 accepted too).
inline KeyEv pollKeys(String *buf, bool digitsOnly, int *nav = nullptr) {
    M5Cardputer.update();
    if (nav) *nav = 0;
    if (!M5Cardputer.Keyboard.isChange() || !M5Cardputer.Keyboard.isPressed()) return K_NONE;
    auto st = M5Cardputer.Keyboard.keysState();
    bool enter = st.enter, esc = false;
    for (auto k : st.hid_keys) { if (k == 0x28) enter = true; if (k == 0x29 || k == 0x35) esc = true; }
    if (esc)   return K_ESC;
    if (enter) return K_ENTER;
    if (st.tab) return K_TAB;
    if (buf) {
        if (st.del && buf->length()) buf->remove(buf->length() - 1);
        if (!st.fn)
            for (auto c : st.word) {
                if (c < 32 || c > 126) continue;
                if (digitsOnly && (c < '0' || c > '9')) continue;
                *buf += (char)c;
            }
    } else if (nav) {
        for (auto c : st.word) {
            if (c == ';') *nav = -1;
            if (c == '.') *nav = 1;
            if (c == '`' || c == 'h' || c == 'H') return K_ESC;   // house "back" keys
        }
    }
    return K_NONE;
}

// Scan list for an SSID field (his ask, 2026-11-10: pick from nearby
// networks instead of typing). Strongest first, duplicates (mesh/extenders
// sharing a name) collapsed. ;/. pick, ENT choose, [tab] = type it instead,
// ESC = back. Returns 1 picked, 0 type manually, -1 cancelled.
// Drops any connection in progress: an ESP32 scan fails while STA is
// mid-connect, so the caller must reconnect afterwards (menu() does).
inline int pickSsid(String &out, M5Canvas &cv) {
    Theme &t = theme();
    cv.fillScreen(t.bg);
    cv.setTextSize(1);
    cv.setTextColor(t.accent);
    cv.setCursor(8, 8);
    cv.print("SCANNING FOR WIFI...");
    cv.pushSprite(0, 0);   // one-off frame before a blocking call: allowed
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    delay(100);
    int n = WiFi.scanNetworks();
    std::vector<String> names;
    std::vector<int> rssi;
    for (int i = 0; i < n; i++) {
        String nm = WiFi.SSID(i);
        if (!nm.length()) continue;            // hidden networks: type those
        bool dup = false;
        for (size_t j = 0; j < names.size(); j++)
            if (names[j] == nm) { dup = true; if (WiFi.RSSI(i) > rssi[j]) rssi[j] = WiFi.RSSI(i); }
        if (!dup) { names.push_back(nm); rssi.push_back(WiFi.RSSI(i)); }
    }
    WiFi.scanDelete();
    for (size_t a = 0; a < names.size(); a++)       // tiny list: selection sort by RSSI
        for (size_t b = a + 1; b < names.size(); b++)
            if (rssi[b] > rssi[a]) { std::swap(rssi[a], rssi[b]); std::swap(names[a], names[b]); }
    if (names.empty()) return 0;               // nothing heard: straight to typing

    int sel = 0;
    const int rows = 5, rowH = 18, y0 = 26;
    for (;;) {
        int nav = 0;
        KeyEv e = pollKeys(nullptr, false, &nav);
        if (e == K_ESC) return -1;
        if (e == K_TAB) return 0;
        if (e == K_ENTER) { out = names[sel]; return 1; }
        if (nav) sel = (sel + nav + (int)names.size()) % (int)names.size();
        cv.fillScreen(t.bg);
        cv.setTextColor(t.accent);
        cv.setCursor(8, 8);
        cv.printf("PICK WIFI  (%d found)", (int)names.size());
        int first = sel >= rows ? sel - rows + 1 : 0;
        for (int r = 0; r < rows && first + r < (int)names.size(); r++) {
            int i = first + r, y = y0 + r * rowH;
            if (i == sel) cv.fillRoundRect(2, y - 3, 236, rowH - 2, 2, t.panel);
            cv.setTextColor(i == sel ? TFT_WHITE : t.text);
            cv.setCursor(8, y);
            String nm = names[i];
            if (nm.length() > 28) nm = nm.substring(0, 27) + "~";   // 28*6 = 168px
            cv.print(nm);
            cv.setTextColor(t.dim);
            cv.setCursor(196, y);
            cv.printf("%ddB", rssi[i]);
        }
        cv.setTextColor(t.faint);
        cv.setCursor(8, 122);
        cv.print(";/. pick ENT use [tab]type ESC");
        cv.pushSprite(0, 0);
        delay(15);
    }
}

// Edit one field (used by menu()). step/steps > 0 shows an "n/m" counter.
// Returns false on ESC (field untouched).
inline bool editField(Store &s, size_t idx, M5Canvas &cv, const char *title,
                      int step = 0, int steps = 0) {
    Theme &t = theme();
    Field &f = s.at(idx);
    String buf = f.val;
    if (f.kind == SSID) {
        int r = pickSsid(buf, cv);
        if (r < 0) return false;
        if (r > 0) { f.val = buf; return true; }
        // r == 0: fall through to typing (hidden network, or he chose to)
    }
    bool bad = false, reveal = false;   // [tab] shows a secret while typing it
    for (;;) {
        KeyEv e = pollKeys(&buf, f.kind == PORT);
        if (e == K_ESC) return false;
        if (e == K_TAB) reveal = !reveal;
        if (e == K_ENTER) {
            if (f.required && Store::normalise(f.kind, buf).length() == 0) bad = true;
            else if (buf.length() && !Store::valid(f.kind, buf)) bad = true;
            else { f.val = buf; return true; }
        }
        cv.fillScreen(t.bg);
        cv.setTextSize(2);
        cv.setTextColor(t.accent);
        cv.setCursor(8, 6);
        cv.print(title);
        cv.setTextSize(1);
        if (steps > 0) {
            cv.setTextColor(t.faint);
            cv.setCursor(206, 12);
            cv.printf("%d/%d", step, steps);
        }
        cv.setTextColor(t.text);
        cv.setCursor(10, 34);
        cv.print(f.label);
        cv.drawRect(8, 48, 224, 22, t.border);
        cv.setTextColor(TFT_WHITE);
        cv.setCursor(12, 55);
        String shown;
        if (f.kind == SECRET && !reveal) for (size_t i = 0; i < buf.length(); i++) shown += '*';
        else shown = buf;
        if (shown.length() > 35) shown = shown.substring(shown.length() - 35);   // 6px/char, 210px box
        cv.print(shown + "_");
        if (bad) {
            cv.setTextColor(t.err);
            cv.setCursor(10, 76);
            cv.print(f.kind == PORT ? "port must be 1-65535" : "this one can't be blank");
        }
        cv.setTextColor(t.dim);
        cv.setCursor(10, 92);
        cv.print(steps > 0 ? "[ENT] next  [ESC] cancel setup" : "[ENT] save  [ESC] discard");
        cv.setCursor(10, 104);
        cv.print(f.kind == SECRET ? "[del] backspace  [tab] show/hide" : "[del] backspace");
        cv.pushSprite(0, 0);
        delay(15);
    }
}

// Scrollable list of every setting: ;/. pick, ENT edit (saved immediately),
// ESC/`/h leaves. Secrets show as "(set)"/"(blank)", never the value.
// Returns true if anything was saved (caller should reconnect).
inline bool menu(Store &s, M5Canvas &cv, const char *title) {
    Theme &t = theme();
    int sel = 0;
    bool changed = false, saveFailed = false;
    const int rows = 5, rowH = 18, y0 = 26;
    for (;;) {
        int nav = 0;
        KeyEv e = pollKeys(nullptr, false, &nav);
        if (e == K_ESC) return changed;
        if (nav) sel = (sel + nav + (int)s.size()) % (int)s.size();
        if (e == K_ENTER) {
            if (editField(s, sel, cv, "EDIT SETTING")) { saveFailed = !s.save(); changed = true; }
            if (s.at(sel).kind == SSID) changed = true;   // a scan dropped WiFi: reconnect either way
        }

        cv.fillScreen(t.bg);
        cv.setTextSize(1);
        cv.setTextColor(t.accent);
        cv.setCursor(8, 8);
        cv.print(title);
        int first = sel >= rows ? sel - rows + 1 : 0;
        for (int r = 0; r < rows && first + r < (int)s.size(); r++) {
            int i = first + r, y = y0 + r * rowH;
            Field &f = s.at(i);
            if (i == sel) cv.fillRoundRect(2, y - 3, 236, rowH - 2, 2, t.panel);
            cv.setTextColor(i == sel ? t.text : t.dim);
            cv.setCursor(8, y);
            String lab = f.label;
            if (lab.length() > 18) lab = lab.substring(0, 18);           // 18*6 = 108px
            cv.print(lab);
            cv.setCursor(122, y);
            String v = f.kind == SECRET ? String(f.val.length() ? "(set)" : "(blank)")
                                        : (f.val.length() ? f.val : String("--"));
            if (v.length() > 18) v = v.substring(0, 17) + "~";           // 122 + 108 = 230
            cv.setTextColor(f.required && !f.val.length() ? t.err : (i == sel ? TFT_WHITE : t.text));
            cv.print(v);
        }
        if (saveFailed) {
            cv.setTextColor(t.err);
            cv.setCursor(150, 8);
            cv.print("SAVE FAILED");
            cv.setCursor(8, 111);
            String why = s.lastError();
            if (why.length() > 38) why = why.substring(0, 38);   // 38*6 = 228px
            cv.print(why);
        }
        cv.setTextColor(t.faint);
        cv.setCursor(8, 122);
        cv.print(";/. pick  ENT edit  ESC done");
        cv.pushSprite(0, 0);
        delay(15);
    }
}

}  // namespace netcfg
