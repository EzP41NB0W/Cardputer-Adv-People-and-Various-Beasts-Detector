// netcfg — connection settings kept in NVS, never in source.
// Canonical copy: claude-sync/code/esp-netcfg/lib/netcfg/. Projects VENDOR this
// folder into their own lib/netcfg/ (copy, don't edit the copy — fix it here
// and re-copy). See esp-netcfg/README.md for the why.
//
// A firmware declares its settings as a Field table:
//
//   netcfg::Field NET_FIELDS[] = {
//     {"ssid", "WiFi name (SSID)",       netcfg::SSID,   "",   true},
//     {"pass", "WiFi password (blank=open)", netcfg::SECRET, "", false},
//     {"host", "Hub IP / host",          netcfg::HOST,   "",   true},
//     {"port", "Hub port",               netcfg::PORT,   "80", true},
//   };
//   netcfg::Store net("myfw", NET_FIELDS, 4);
//
// Defaults may be blank or generic (a port). NEVER a credential or a house IP:
// that is the whole point. NVS keys max 15 chars; namespace max 15 chars.
#pragma once
#include <Arduino.h>
#include <Preferences.h>
#include <nvs.h>
#include <FS.h>
#include <esp_mac.h>
#include <mbedtls/sha256.h>
#include <vector>

namespace netcfg {

enum Kind : uint8_t {
    STR,     // free text
    SSID,    // WiFi network name: front-ends offer a scan list first
    SECRET,  // masked on screen, never printed to serial or the web page
    HOST,    // IP or hostname; "http://" and trailing "/" are stripped on save
    PORT     // 1..65535, digits only
};

struct Field {
    const char *key;
    const char *label;
    Kind        kind;
    const char *def;
    bool        required;
    String      val;
};

class Store {
public:
    Store(const char *ns, Field *fields, size_t n) : ns_(ns), f_(fields), n_(n) {}

    size_t size() const { return n_; }
    Field &at(size_t i) { return f_[i]; }

    // Optional SD-card (or any FS) copy. When set, the file is the primary
    // store and NVS is a best-effort fallback. Why (2026-11-10): apps started
    // through the M5 Launcher share one small NVS partition with the launcher
    // and everything else it has run; on his Cardputer it was full and every
    // write failed ("write ssid"). His call: "save it to sdcard".
    // Format: one key=value per line (values may contain '='; never newlines).
    void useFile(fs::FS &fs, const char *path) { fs_ = &fs; path_ = path; }

    // Storage -> RAM: the file if there is one, else NVS, else defaults.
    void load() {
        for (size_t i = 0; i < n_; i++) f_[i].val = f_[i].def;
        if (fs_ && loadFile()) { src_ = "SD"; return; }
        Preferences p;
        if (p.begin(ns_, true)) {
            for (size_t i = 0; i < n_; i++) f_[i].val = p.getString(f_[i].key, f_[i].def);
            p.end();
            src_ = "NVS";
        }
    }
    // RAM -> storage, after normalising. Every copy is read back. Returns
    // true if at least one copy holds; lastError() names what broke in words
    // a screenshot can carry (no serial needed).
    bool save() {
        err_ = "";
        for (size_t i = 0; i < n_; i++) f_[i].val = normalise(f_[i].kind, f_[i].val);
        String fileErr, nvsErr;
        bool fileOk = fs_ ? saveFile(fileErr) : false;
        bool nvsOk  = saveNvs(nvsErr);
        if (fileOk || nvsOk) return true;
        err_ = fs_ ? "SD " + fileErr + " | NVS " + nvsErr : nvsErr;
        return false;
    }
    // Where load() found the settings: "SD", "NVS" or "" (defaults).
    const char *source() const { return src_; }
    const String &lastError() const { return err_; }
    // Wipe NVS and reset RAM to defaults.
    void clear() {
        if (fs_ && fs_->exists(path_)) fs_->remove(path_);
        Preferences p;
        p.begin(ns_, false);
        p.clear();
        p.end();
        for (size_t i = 0; i < n_; i++) f_[i].val = f_[i].def;
    }
    // True when every required field has a value — i.e. setup is not needed.
    bool provisioned() const {
        for (size_t i = 0; i < n_; i++)
            if (f_[i].required && f_[i].val.length() == 0) return false;
        return true;
    }

    Field *find(const char *key) {
        for (size_t i = 0; i < n_; i++) if (!strcmp(f_[i].key, key)) return &f_[i];
        return nullptr;
    }
    const String &get(const char *key) {
        static const String empty;
        Field *f = find(key);
        return f ? f->val : empty;
    }
    uint16_t port(const char *key) {
        long v = get(key).toInt();
        return (v >= 1 && v <= 65535) ? (uint16_t)v : 0;
    }

    static bool valid(Kind k, const String &v) {
        if (k == PORT) { long n = v.toInt(); return n >= 1 && n <= 65535; }
        return true;
    }
    static String normalise(Kind k, String v) {
        if (k == SECRET) return v;          // passwords may legitimately have spaces
        v.trim();
        if (k == HOST) {
            if (v.startsWith("http://"))  v = v.substring(7);
            if (v.startsWith("https://")) v = v.substring(8);
            while (v.endsWith("/")) v.remove(v.length() - 1);
        }
        return v;
    }

private:
    // SECRET values on the card are sealed to THIS chip: XOR with a SHA-256
    // counter-mode keystream keyed by the factory MAC + namespace. Honest
    // scope: a lost/copied card alone shows gibberish; card + this Cardputer
    // + this source can still recover it (nothing on a self-booting device
    // can stop that). Stored as "x:<hex>"; a value without the prefix is
    // read as plain, so a hand-edited card file still works.
    void keystream(uint8_t *out, size_t len) const {
        uint8_t mac[6] = {0};
        esp_efuse_mac_get_default(mac);
        uint8_t blk[32];
        for (uint32_t ctr = 0, off = 0; off < len; ctr++) {
            mbedtls_sha256_context c;
            mbedtls_sha256_init(&c);
            mbedtls_sha256_starts(&c, 0);
            mbedtls_sha256_update(&c, (const uint8_t *)"netcfg-seal-v1", 14);
            mbedtls_sha256_update(&c, mac, 6);
            mbedtls_sha256_update(&c, (const uint8_t *)ns_, strlen(ns_));
            mbedtls_sha256_update(&c, (const uint8_t *)&ctr, 4);
            mbedtls_sha256_finish(&c, blk);
            mbedtls_sha256_free(&c);
            for (size_t j = 0; j < 32 && off < len; j++) out[off++] = blk[j];
        }
    }
    String seal(const String &v) const {
        if (!v.length()) return "";
        std::vector<uint8_t> ks(v.length());
        keystream(ks.data(), ks.size());
        String o = "x:";
        char h[3];
        for (size_t i = 0; i < v.length(); i++) { snprintf(h, 3, "%02x", (uint8_t)v[i] ^ ks[i]); o += h; }
        return o;
    }
    String unseal(const String &v) const {
        if (!v.startsWith("x:")) return v;
        size_t n = (v.length() - 2) / 2;
        std::vector<uint8_t> ks(n);
        keystream(ks.data(), n);
        String o;
        for (size_t i = 0; i < n; i++)
            o += (char)(strtoul(v.substring(2 + i * 2, 4 + i * 2).c_str(), nullptr, 16) ^ ks[i]);
        return o;
    }
    bool loadFile() {
        if (!fs_->exists(path_)) return false;
        File fh = fs_->open(path_, "r");
        if (!fh) return false;
        while (fh.available()) {
            String ln = fh.readStringUntil('\n');
            if (ln.endsWith("\r")) ln.remove(ln.length() - 1);
            int eq = ln.indexOf('=');
            if (eq <= 0) continue;
            String k = ln.substring(0, eq);
            for (size_t i = 0; i < n_; i++)
                if (k == f_[i].key) {
                    String v = ln.substring(eq + 1);
                    f_[i].val = (f_[i].kind == SECRET) ? unseal(v) : v;
                }
        }
        fh.close();
        return true;
    }
    bool saveFile(String &why) {
        String dir = String(path_).substring(0, String(path_).lastIndexOf('/'));
        if (dir.length() && !fs_->exists(dir)) fs_->mkdir(dir);
        File fh = fs_->open(path_, "w");
        if (!fh) { why = "open failed (card in?)"; return false; }
        for (size_t i = 0; i < n_; i++)
            fh.printf("%s=%s\n", f_[i].key,
                      (f_[i].kind == SECRET ? seal(f_[i].val) : f_[i].val).c_str());
        fh.close();
        std::vector<String> want;                       // read back: did the card keep it?
        for (size_t i = 0; i < n_; i++) want.push_back(f_[i].val);
        bool ok = loadFile();
        for (size_t i = 0; i < n_ && ok; i++) if (f_[i].val != want[i]) ok = false;
        for (size_t i = 0; i < n_; i++) f_[i].val = want[i];
        if (!ok) why = "readback failed";
        return ok;
    }
    bool saveNvs(String &why) {
        nvs_handle_t h;                                 // raw API: Preferences hides the error code
        esp_err_t e = nvs_open(ns_, NVS_READWRITE, &h);
        if (e != ESP_OK) { why = String("open ") + esp_err_to_name(e); return false; }
        for (size_t i = 0; i < n_ && e == ESP_OK; i++) {
            e = nvs_set_str(h, f_[i].key, f_[i].val.c_str());
            if (e != ESP_OK) why = String("write ") + f_[i].key + " " + esp_err_to_name(e);
        }
        if (e == ESP_OK && (e = nvs_commit(h)) != ESP_OK) why = String("commit ") + esp_err_to_name(e);
        nvs_close(h);
        return e == ESP_OK;
    }

    const char *ns_;
    Field      *f_;
    size_t      n_;
    String      err_;
    fs::FS     *fs_   = nullptr;
    const char *path_ = nullptr;
    const char *src_  = "";
};

}  // namespace netcfg
