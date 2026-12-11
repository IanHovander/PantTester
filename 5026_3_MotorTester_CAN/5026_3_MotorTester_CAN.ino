#include <Arduino.h>
#include "DebugConfig.h"   // DEBUG_MODE: console logging + WiFi/web/OTA on (1) or off (0)
#include <U8g2lib.h>
#include <ezButton.h>

#include "Joystick.h"
#include "BatterySensor.h"
#include "MotorController.h"

#include "Controller.h"
#include "View.h"
#include "uiState.h"
#include "StateStore.h"
#include "JoystickCal.h"
#if WIFI_WEB
#include "WebMonitor.h"
#endif
#if MOTOR_BUS_CAN
#include "CanBus.h"
#include "CanConsole.h"
#include "Tuner.h"
#endif

// Set while the CAN console streams frames to a PC (see DebugConfig.h).
volatile bool g_dbgSerialMute = false;

//----- PINS (ESP32-C3-MINI-1U; numbers are GPIO / IOn) --------
// Joystick
const int VRX_PIN         = 0;   // IO0  ADC1_CH0
const int VRY_PIN         = 1;   // IO1  ADC1_CH1
const int SW_PIN          = 6;   // IO6  JOY_SW

// Battery
const int BATTERY_PIN     = 3;   // IO3  ADC1_CH3 (BATT_SENSE)

// I2C (SSD1306 OLED)
const int I2C_SCL_PIN     = 4;   // IO4
const int I2C_SDA_PIN     = 5;   // IO5

#if MOTOR_BUS_CAN
// CAN board: IO21/IO20 run the TWAI controller into the SN65HVD230 (U6).
const int CAN_TX_PIN      = 21;  // IO21 / U0TXD -> TWAI_TX net -> U6.1 (D)
const int CAN_RX_PIN      = 20;  // IO20 / U0RXD <- TWAI_RX net <- U6.4 (R)
const int M3_PWM_PIN_HIZ  = 7;   // IO7 left as an input: if R18 was left fitted
                                 // it must not drive the shared CANH line.
#endif

// Motor PWM outputs
// NOTE: on the 5026_3 PCB the M1/M2 connector pads are cross-wired to the C3:
// the M1 output pad is routed to IO21 and the M2 output pad to IO20. Pin
// assignments below are swapped to compensate so UI "M1" drives the M1 pad.
const int MOTOR_1_PWM_PIN = 21;  // IO21 / U0TXD (TWAI_TX) -> M1 pad  -- see UART note
const int MOTOR_2_PWM_PIN = 20;  // IO20 / U0RXD (TWAI_RX) -> M2 pad  -- see UART note
const int MOTOR_3_PWM_PIN = 7;   // IO7
// NOTE: M1/M2 sit on the UART0 pins. Enable "USB CDC On Boot" so Serial runs
// over USB and doesn't fight GPIO20/21 while they're driven as PWM.

// --- SUBSYSTEMS ---
// Shared UI state
UiState uiState;

// Persistent storage (NVS)
StateStore stateStore(uiState);

// Per-board joystick calibration (NVS)
JoystickCal joyCal;

// Subsystems
Joystick        joystick(uiState, joyCal, VRX_PIN, VRY_PIN, SW_PIN);
BatterySensor   battery(uiState, joyCal, BATTERY_PIN);
#if MOTOR_BUS_CAN
MotorController motor1(uiState, 1, -1);   // -1 = driven over CAN
MotorController motor2(uiState, 2, -1);
MotorController motor3(uiState, 3, -1);
#else
MotorController motor1(uiState, 1, MOTOR_1_PWM_PIN);
MotorController motor2(uiState, 2, MOTOR_2_PWM_PIN);
MotorController motor3(uiState, 3, MOTOR_3_PWM_PIN);
#endif

// Controller/View
Controller      controller(uiState, joystick, battery, motor1, motor2, motor3);
View            view(uiState, I2C_SCL_PIN, I2C_SDA_PIN);
#if MOTOR_BUS_CAN
Tuner           tuner(uiState, joystick);
#endif

#if WIFI_WEB
// Web diagnostics (serial-monitor replacement) -> open network "MotorTester",
// then http://192.168.4.1 . Leave WIFI_SSID/PASS empty for the open AP.
const char WIFI_SSID[] = "";
const char WIFI_PASS[] = "";
WebMonitor      webMonitor(uiState, "MotorTester", WIFI_SSID, WIFI_PASS);
#endif

// ---------- Boot-time calibration (entered by holding the button at power-up) ----------
// Virgin board (nothing in flash): a factory sweep also auto-captures the 12V
// voltage scale. Already-calibrated board: a small menu lets you redo the
// joystick range or the voltage alone. Blocking on purpose; only at boot.

static void waitButtonRelease() {
  while (true) {
    joystick.serviceButton();
    if (!joystick.buttonPressedNow()) break;
    delay(5);
  }
  delay(80);
}

// Joystick range sweep. Captures min/max into joyCal (NOT saved to flash here).
// Returns true when the operator commits a valid sweep with a click. If
// allowCancel is set, a click BEFORE a real sweep aborts without saving (so a
// stray click can't trap you or overwrite good calibration with junk); the
// factory first-cal passes false so it must complete.
static bool runJoystickSweep(bool allowCancel) {
  int xMin = 4095, xMax = 0, yMin = 4095, yMax = 0;
  while (true) {
    joystick.serviceButton();
    int x = joystick.readXProc();
    int y = joystick.readYProc();
    if (x < xMin) xMin = x;
    if (x > xMax) xMax = x;
    if (y < yMin) yMin = y;
    if (y > yMax) yMax = y;

    view.showCalibration(xMin, xMax, yMin, yMax);

    if (joystick.buttonClickEdge()) {
      if ((xMax - xMin) >= 800 && (yMax - yMin) >= 800) {
        joyCal.xMin = xMin; joyCal.xMax = xMax;
        joyCal.yMin = yMin; joyCal.yMax = yMax;
        return true;
      }
      if (allowCancel) {
        view.showMessage("Cancelled", "(no change)");
        delay(800);
        return false;          // stray click / no real sweep -> abort, keep old cal
      }
      view.showMessage("Sweep more,", "then click.");
      delay(900);
    }
    delay(10);
  }
}

// 12V voltage calibration. Sets joyCal.voltScale (NOT saved here). Returns true
// if a sane (~12V) reading was captured on the click.
static bool runVoltageCal() {
  while (true) {
    joystick.serviceButton();
    view.showVoltageCal(battery.avgVoltRaw(8) * joyCal.voltScale);

    if (joystick.buttonClickEdge()) {
      double vRaw = battery.avgVoltRaw(32);   // uncalibrated interpreted volts
      if (vRaw >= 5.0 && vRaw <= 20.0) {
        joyCal.voltScale = 12.0 / vRaw;
        return true;
      }
      view.showMessage("No ~12V seen.", "Check supply.");
      delay(1200);
      return false;
    }
    delay(20);
  }
}

// First-ever calibration (factory): sweep the joystick AND auto-scale voltage to
// the 12V supply that is assumed present. Saves both to flash.
static void runFactoryCalibration() {
  view.showMessage("FACTORY CAL", "12V on, sweep");
  delay(1000);
  waitButtonRelease();

  if (runJoystickSweep(false)) {   // factory: must complete (no cancel)
    double vRaw = battery.avgVoltRaw(32);
    if (vRaw >= 5.0 && vRaw <= 20.0) joyCal.voltScale = 12.0 / vRaw;  // else leave 1.0
    joyCal.save();

    char l2[24];
    snprintf(l2, sizeof(l2), "vscale %.3f", joyCal.voltScale);
    view.showMessage("Saved!", l2);
    delay(1200);
  }
}

// Re-calibration menu (board already calibrated -> joystick works for nav).
static void runCalibrationMenu() {
  waitButtonRelease();
  int sel = 0;                      // 0=Exit (safe default), 1=Joystick, 2=Voltage
  bool prevUp = false, prevDown = false;

  while (true) {
    joystick.serviceButton();
    view.showCalMenu(sel);

    int y = joystick.readYProc();   // small = up, large = down
    bool up   = (y <= joyCal.yMin + 300);
    bool down = (y >= joyCal.yMax - 300);
    if (up   && !prevUp)   sel = (sel + 2) % 3;   // move up
    if (down && !prevDown) sel = (sel + 1) % 3;   // move down
    prevUp = up; prevDown = down;

    if (joystick.buttonClickEdge()) {
      waitButtonRelease();
      if (sel == 0) {
        return;                     // Exit (default highlight -> a stray click is safe)
      } else if (sel == 1) {
        if (runJoystickSweep(true)) { joyCal.save(); view.showMessage("Joystick saved", nullptr); delay(900); }
      } else {
        if (runVoltageCal())        { joyCal.save(); view.showMessage("Voltage saved", nullptr); delay(900); }
      }
      waitButtonRelease();
    }
    delay(10);
  }
}

void setup() {
#if MOTOR_BUS_CAN
  // The CAN console needs the USB serial port in every build (it's the PC
  // link), with room for bursts of frames.
  Serial.setRxBufferSize(16384);   // absorbs PC bursts (firmware updates)
  Serial.setTxBufferSize(4096);
  Serial.begin(115200);
  // Never wait on USB output: with no PC reading the port (powered from a
  // charger or a closed terminal) the buffer fills and every print would
  // stall the loop up to ~2 s (100 ms x 20 tries), longer the more it prints.
  Serial.setTxTimeoutMs(0);
  pinMode(M3_PWM_PIN_HIZ, INPUT);
  bool canOk = Can::begin(CAN_TX_PIN, CAN_RX_PIN);
  CanConsole::begin();
  DBG_PRINTF("CAN: TWAI on TX=IO%d RX=IO%d @1M -> %s\n", CAN_TX_PIN, CAN_RX_PIN, canOk ? "ok" : "FAILED");
#else
  DBG_BEGIN(115200);
#endif

  view.begin();          // OLED up first (needed for calibration prompts)
  uiState.oledAddr = view.oledAddress();   // shown on the web page (System card)

  // Persistent load must happen BEFORE controller.begin() (Joystick.begin()
  // syncs its held-percent from the restored uiState).
  stateStore.begin();
  stateStore.load();

  joyCal.begin();
  joyCal.load();

  controller.begin();    // joystick (ADC + button), battery, motors
#if MOTOR_BUS_CAN
  tuner.begin();
  view.attachTuner(&tuner);
  CanConsole::setTextHook([](int argc, char **argv) { return tuner.consoleCmd(argc, argv); });
  CanConsole::setJoyHook([](float x, float y, bool b, uint32_t ms) { joystick.inject(x, y, b, ms); });
  CanConsole::setFrameDumpHook([]() { view.requestFrameDump(); });
  CanConsole::setUiHook([](int open, int m, int font) {
    if (open >= 2) { if (m >= 1 && m <= (int)MOTOR_COUNT) uiState.motor = (UiMotor)(m - 1);
                     uiState.tunerOpen = true; tuner.devHome(font < 0 ? 0 : font); return; }   // !ui 2 M ITEM
    if (font >= 0) Tuner::setTrialFont(font);
    if (m >= 1 && m <= (int)MOTOR_COUNT) uiState.motor = (UiMotor)(m - 1);
    uiState.focus = FOCUS_MOTOR_TOP;
    uiState.tunerOpen = open != 0;   // Tuner::step() resets to its home page on open
  });
#endif

  // Auto-center every boot: capture the resting stick as center + deadzone.
  joystick.captureCenter();

  // Calibration: hold the joystick button during power-up.
  for (int i = 0; i < 12; i++) { joystick.serviceButton(); delay(5); }
  if (joystick.buttonPressedNow()) {
    if (!joyCal.loaded) runFactoryCalibration();  // virgin board: joystick + auto 12V
    else                runCalibrationMenu();      // already calibrated: pick what to redo
    joystick.captureCenter();                      // re-center (stick released now)
  }

#if WIFI_WEB
  webMonitor.begin();    // WiFi + web server + OTA
#endif
}

void loop() {
  controller.step();    // joystick + battery + motor updates uiState
#if MOTOR_BUS_CAN
  // Heartbeat "Auto": the spoofed roboRIO heartbeat says ENABLED only while
  // Run is held -- the same dead-man the PWM build has.
  tuner.step();         // Tuner screens (long press), if open
  Can::setRunHeld(uiState.motorActive || uiState.tunerRun);
  {   // dev: a slow pass while running would lapse the run lease (CanBus.cpp)
    static uint32_t lastMs = 0;
    const uint32_t nowMs = millis();
    if ((uiState.motorActive || uiState.tunerRun) && lastMs && nowMs - lastMs > 120)
      Serial.printf("#gap %lu ms\n", (unsigned long)(nowMs - lastMs));
    lastMs = nowMs;
  }
  CanConsole::step();   // PC commands (slcan + '!' extensions)
#endif
  stateStore.step();    // persist uiState changes (delayed, wear-safe)
  view.step();          // render from uiState (also re-finds a late OLED)
  uiState.oledAddr = view.oledAddress();
#if WIFI_WEB
  webMonitor.step();    // serve the web dashboard + OTA
#endif
}
