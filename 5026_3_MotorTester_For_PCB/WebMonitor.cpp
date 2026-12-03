#include "DebugConfig.h"
#if DEBUG_MODE   // whole file: WiFi, web dashboard and OTA exist only in debug builds

#include "WebMonitor.h"

#include <WiFi.h>
#include <WiFiManager.h>     // "WiFiManager" by tzapu (Library Manager)
#include <ESPmDNS.h>         // built into the ESP32 core
#include <ArduinoOTA.h>      // built into the ESP32 core (wireless firmware upload)
#include "webpage.h"         // PAGE_HTML

// --- Bring-up mode ---
// 1 = broadcast an unconditional OPEN access point named <hostname> and serve
//     the page at http://192.168.4.1 . No saved credentials, no captive portal,
//     no timeout -- the network stays up forever. Use this to prove the C3's
//     radio + web server work in isolation.
// 0 = normal: hardcoded creds (if set) else the WiFiManager captive portal.
#define WIFI_BRINGUP_SOFTAP 1

namespace {
  // Firmware version shown on the page so you can confirm which build is
  // running after a (wireless) OTA push. FW_BUILD is the compile timestamp.
  #define FW_VERSION "1.0.0"
  #define FW_BUILD   __DATE__ " " __TIME__

  // Wireless firmware upload. After one final USB flash of this sketch, the
  // board appears in Arduino IDE -> Tools -> Port as a network port; select it
  // and Upload as usual. SET YOUR OWN PASSWORD HERE before you flash: anyone on
  // the same network who knows it can reflash the board.
  constexpr const char *OTA_PASSWORD = "change-me";

  // --- Driver-free (bit-banged) I2C probe ---------------------------------
  // Pure GPIO with fixed delays, so it can never wedge like the hardware Wire
  // driver can on an unpowered / pull-up-less bus. "High" = release the line to
  // the pull-up (external, or the C3's internal ~45k via INPUT_PULLUP); "low" =
  // actively drive it (open-drain emulation).
  inline void i2cDelay()          { delayMicroseconds(5); }   // ~100 kHz-ish
  inline void sclHigh(int p)      { pinMode(p, INPUT_PULLUP); }
  inline void sclLow (int p)      { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  inline void sdaHigh(int p)      { pinMode(p, INPUT_PULLUP); }
  inline void sdaLow (int p)      { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  inline int  sdaRead(int p)      { pinMode(p, INPUT_PULLUP); return digitalRead(p); }

  // Address a device for write and see if it ACKs. Returns true on ACK.
  bool i2cProbe(int sda, int scl, uint8_t addr) {
    sdaHigh(sda); sclHigh(scl); i2cDelay();
    sdaLow(sda);  i2cDelay();               // START (SDA falls while SCL high)
    sclLow(scl);  i2cDelay();

    uint8_t b = (uint8_t)((addr << 1) | 0); // 7-bit addr + write bit
    for (int i = 0; i < 8; i++) {
      if (b & 0x80) sdaHigh(sda); else sdaLow(sda);
      i2cDelay();
      sclHigh(scl); i2cDelay();             // clock the bit
      sclLow(scl);  i2cDelay();
      b <<= 1;
    }

    sdaHigh(sda); i2cDelay();               // release SDA for the ACK
    sclHigh(scl); i2cDelay();
    int ack = sdaRead(sda);                 // slave pulls low to ACK
    sclLow(scl);  i2cDelay();

    sdaLow(sda);  i2cDelay();               // STOP (SDA rises while SCL high)
    sclHigh(scl); i2cDelay();
    sdaHigh(sda); i2cDelay();
    return ack == 0;
  }
}

WebMonitor::WebMonitor(UiState &state, const char *hostname,
                       const char *ssid, const char *pass)
  : _state(state),
    _hostname(hostname),
    _ssid(ssid),
    _pass(pass),
    _server(80),
    _wifiUp(false),
    _i2cScan(false),
    _i2cSda(-1),
    _i2cScl(-1)
{
}

void WebMonitor::enableI2CScan(int sdaPin, int sclPin) {
  _i2cScan = true;
  _i2cSda  = sdaPin;
  _i2cScl  = sclPin;
}

void WebMonitor::begin() {
#if WIFI_BRINGUP_SOFTAP
  // --- Bring-up: unconditional open access point ---
  // Always broadcasts an open network named <hostname>; page at 192.168.4.1.
  WiFi.persistent(false);            // don't churn flash with AP config
  WiFi.mode(WIFI_AP);
  _wifiUp = WiFi.softAP(_hostname);  // open (no password)
  delay(100);                        // let the AP interface come up
  DBG_PRINTF("SoftAP '%s' %s. Join it, then open http://%s\n",
                _hostname, _wifiUp ? "started" : "FAILED to start",
                WiFi.softAPIP().toString().c_str());

#else
  // --- Option A: hardcoded credentials (set ssid/pass in the sketch) ---
  // If an SSID was provided, connect straight to it. Handy for a quick bench
  // test -- no phone/AP dance. Falls through to the portal if it can't connect.
  if (_ssid && _ssid[0] != '\0') {
    DBG_PRINTF("Connecting to WiFi '%s'", _ssid);
    WiFi.mode(WIFI_STA);
    WiFi.begin(_ssid, _pass);
    unsigned long start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < 20000) {
      delay(250);
      DBG_PRINT('.');
    }
    DBG_PRINTLN();
    _wifiUp = (WiFi.status() == WL_CONNECTED);
    if (!_wifiUp)
      DBG_PRINTLN("Direct connect failed; opening the setup portal.");
  }

  // --- Option B: WiFiManager captive portal (default) ---
  // No saved WiFi (and no hardcoded creds): the board opens an access point
  // named "MotorTester-Setup". Join it from a phone/laptop, pick your network,
  // and enter the password; the board reboots onto your WiFi. To wipe saved
  // WiFi later, uncomment wm.resetSettings() below, flash once, then re-comment.
  if (!_wifiUp) {
    WiFiManager wm;
    // wm.resetSettings();
    wm.setConfigPortalTimeout(180);   // give up after 3 min if no one connects
    wm.setMinimumSignalQuality(20);   // hide APs weaker than 20% (faster scan)

    String apName = String(_hostname) + "-Setup";
    _wifiUp = wm.autoConnect(apName.c_str());
  }
#endif

  if (!_wifiUp) {
    // No WiFi is fine -- the motor tester still runs; there's just no web UI.
    DBG_PRINTLN("WiFi not up; running without the web monitor.");
    return;
  }

#if !WIFI_BRINGUP_SOFTAP
  DBG_PRINT("WiFi connected. IP: ");
  DBG_PRINTLN(WiFi.localIP());
  WiFi.setSleep(false);   // disable modem power-save: steadier TCP + OTA
#endif

  if (MDNS.begin(_hostname)) {
    MDNS.addService("http", "tcp", 80);
    DBG_PRINTF("Open http://%s.local\n", _hostname);
  }

  // Wireless firmware upload (Arduino IDE network port), same mDNS hostname.
  ArduinoOTA.setHostname(_hostname);
  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.onStart([]() { DBG_PRINTLN("OTA update starting..."); });
  ArduinoOTA.onEnd([]()   { DBG_PRINTLN("\nOTA complete; rebooting."); });
  ArduinoOTA.onError([](ota_error_t e) { DBG_PRINTF("OTA error [%u]\n", e); });
  ArduinoOTA.begin();

  _server.on("/",     [this]() { handleRoot(); });
  _server.on("/data", [this]() { handleData(); });

  if (_i2cScan) {
    _server.on("/i2c", [this]() { handleI2CScan(); });
    DBG_PRINTF("I2C scanner ready (SDA=%d, SCL=%d)\n", _i2cSda, _i2cScl);
  }

  _server.begin();
  DBG_PRINTLN("Web monitor started.");
}

// Probe every 7-bit address (bit-banged) and report which ones ACK, plus the
// idle levels of the two lines. Runs on demand from the page's Scan button.
void WebMonitor::handleI2CScan() {
  // Idle line levels with pull-ups engaged: both should read HIGH (1) on a
  // healthy bus. A line stuck LOW (0) means a short, no power, or no pull-up.
  pinMode(_i2cSda, INPUT_PULLUP);
  pinMode(_i2cScl, INPUT_PULLUP);
  delayMicroseconds(50);
  int sdaIdle = digitalRead(_i2cSda);
  int sclIdle = digitalRead(_i2cScl);

  String out = "{\"sda\":" + String(_i2cSda) +
               ",\"scl\":" + String(_i2cScl) +
               ",\"sdaIdle\":" + String(sdaIdle) +
               ",\"sclIdle\":" + String(sclIdle) +
               ",\"found\":[";
  int count = 0;
  char buf[6];
  for (uint8_t addr = 1; addr < 127; addr++) {
    if (i2cProbe(_i2cSda, _i2cScl, addr)) {
      if (count) out += ",";
      snprintf(buf, sizeof(buf), "\"0x%02X\"", addr);
      out += buf;
      count++;
    }
    delay(0);   // yield to WiFi between probes
  }
  out += "],\"count\":" + String(count) + "}";
  _server.send(200, "application/json", out);
}

void WebMonitor::step() {
  if (!_wifiUp) return;
  _server.handleClient();
  ArduinoOTA.handle();
}

void WebMonitor::handleRoot() {
  // Don't let the browser cache the page, so firmware page changes always show
  // (a stale cached page can leave the JS out of sync with the device).
  _server.sendHeader("Cache-Control", "no-store");
  _server.send_P(200, "text/html", PAGE_HTML);
}

void WebMonitor::handleData() {
  _server.send(200, "application/json", buildJson());
}

String WebMonitor::buildJson() {
  bool staUp = WiFi.status() == WL_CONNECTED;
  bool apUp  = (WiFi.getMode() & WIFI_MODE_AP) != 0;

  String ssid = staUp ? WiFi.SSID() : (apUp ? (String(_hostname) + " (AP)") : String(""));
  String ip   = staUp ? WiFi.localIP().toString()
                      : (apUp ? WiFi.softAPIP().toString() : String(""));

  String json;
  json.reserve(512);
  json  = "{\"fw\":\"" FW_VERSION "\",\"build\":\"" FW_BUILD "\"";
  json += ",\"ssid\":\"" + ssid + "\"";
  json += ",\"ip\":\""   + ip + "\"";
  json += ",\"rssi\":"   + (staUp ? String(WiFi.RSSI()) : String("null"));
  json += ",\"uptime\":" + String(millis() / 1000);
  json += ",\"heap\":"   + String(ESP.getFreeHeap());
  json += ",\"oled\":"   + String(_state.oledAddr);

  json += ",\"joystick\":{\"x\":" + String(_state.rawX) +
          ",\"y\":" + String(_state.rawY) +
          ",\"button\":" + String(_state.buttonState) + "}";

  json += ",\"battery\":{\"volts\":" + String(_state.batteryVolts) +
          ",\"raw\":" + String(_state.batteryRaw) + "}";

  const char *focusStr = (_state.focus == FOCUS_RUN)          ? "RUN"
                       : (_state.focus == FOCUS_MOTOR_BOTTOM) ? "BOTTOM"
                                                              : "TOP";

  json += ",\"selectedMotor\":" + String((int)_state.motor) +
          ",\"focus\":\"" + String(focusStr) + "\"" +
          ",\"motorActive\":" + String(_state.motorActive ? "true" : "false") +
          ",\"liveAdjust\":" + String(_state.liveAdjust ? "true" : "false");

  json += ",\"motors\":[";
  for (int i = 0; i < (int)MOTOR_COUNT; i++) {
    const char *modeStr = (_state.modes[i] == MODE_BRAKE) ? "BRAKE"
                        : (_state.modes[i] == MODE_OFF)   ? "OFF"
                                                          : "COAST";
    if (i) json += ",";
    json += "{\"percent\":" + String((int)round(_state.percents[i])) +
            ",\"dir\":" + String(_state.directions[i]) +
            ",\"mode\":\"" + String(modeStr) + "\"}";
  }
  json += "]";

  json += "}";
  return json;
}

#endif  // DEBUG_MODE
