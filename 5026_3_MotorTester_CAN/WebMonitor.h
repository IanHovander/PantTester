#ifndef WEB_MONITOR_H
#define WEB_MONITOR_H

#include <Arduino.h>
#include <WebServer.h>
#include "uiState.h"

// Serves a small live-diagnostics web page (a stand-in for the serial monitor).
// Brings up WiFi via a captive portal on first boot, advertises itself over
// mDNS as http://MotorTester.local, and exposes the UiState as JSON at /data.
class WebMonitor {
public:
  // hostname is the mDNS name (http://<hostname>.local) and the OTA/AP base.
  // ssid/pass: leave "" to use the WiFiManager captive portal. If you fill them
  // in, the board connects to that network directly (and only falls back to the
  // portal if the direct connect fails).
  WebMonitor(UiState &state, const char *hostname = "MotorTester",
             const char *ssid = "", const char *pass = "");

  void begin();   // WiFi + mDNS + OTA + web server. Call once in setup().
  void step();    // Service web clients + OTA. Call every loop().

  // Enable the /i2c bus scanner on the given pins (call before begin()).
  void enableI2CScan(int sdaPin, int sclPin);

private:
  UiState    &_state;
  const char *_hostname;
  const char *_ssid;
  const char *_pass;
  WebServer   _server;
  bool        _wifiUp;

  bool _i2cScan;   // /i2c scanner enabled?
  int  _i2cSda;
  int  _i2cScl;

  void   handleRoot();
  void   handleData();
  void   handleI2CScan();
  String buildJson();
};

#endif
