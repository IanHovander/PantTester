#ifndef CAN_BUS_H
#define CAN_BUS_H

// ============================================================================
// CAN engine for the PantTester CAN board (ESP32-C3 TWAI + SN65HVD230).
//
// One FreeRTOS task owns the TWAI driver. It:
//   - receives every frame, tracks which Talon FX device IDs are on the bus,
//     notices a real roboRIO heartbeat, and hands frames to an RX sink (the
//     slcan console streams them to the PC);
//   - sends the spoofed roboRIO heartbeat every 20 ms (see FrcCan.h);
//   - sends motor command frames every 10 ms (once the format is known);
//   - sends up to 8 "periodic slots" the PC sets up for replay experiments;
//   - recovers from bus-off.
// Timing lives in this task so the OLED redraw in loop() can't stall it.
//
// Safety: nothing that can enable a motor runs without a live source.
//   - Heartbeat "Auto" (default): enabled only while the Run button is held.
//   - Heartbeat "Host" and the periodic slots: only while the PC keeps
//     talking (500 ms deadman); unplug the cable or kill the script and the
//     motor disables within ~100 ms of the heartbeat going away.
//   - If a real roboRIO heartbeat is seen, the PantTester never sends its own.
// ============================================================================

#include <Arduino.h>
#include "FrcCan.h"

namespace Can {

struct Frame {
  uint32_t id   = 0;
  bool     ext  = true;
  bool     rtr  = false;
  uint8_t  len  = 0;
  uint8_t  data[8] = {0};
};

enum class Mode : uint8_t { Off = 0, Normal = 1, ListenOnly = 2 };

enum class HbMode : uint8_t {
  Off      = 0,  // never send a heartbeat
  Auto     = 1,  // quiet until Run is pressed; ENABLED only while Run is held,
                 // DISABLED for 10 s after release, then quiet again
  Host     = 2,  // send always; ENABLED only while the PC keeps it alive
  Disabled = 3,  // send always, always DISABLED (lets devices see a "robot")
};

struct Stats {
  uint32_t rxFrames;
  uint32_t txFrames;
  uint32_t txFail;
  uint32_t rxMissed;      // driver RX queue overruns
  uint32_t busOffCount;
  uint8_t  state;         // twai_state_t: 0 stopped, 1 running, 2 bus-off, 3 recovering
  uint8_t  txErrCount;
  uint8_t  rxErrCount;
  uint32_t arbLost;
  uint32_t busErrors;
};

using RxSink = void (*)(const Frame &f, uint32_t tsMicros);

// Start the engine (TX/RX GPIOs). Starts in Normal mode at 1 Mbps.
bool begin(int txPin, int rxPin);

// Reconfigure (applied by the CAN task; blocks up to ~200 ms).
bool setMode(Mode m);
bool setBitrate(uint32_t bps);   // 125k / 250k / 500k / 800k / 1M
Mode mode();
uint32_t bitrate();

// Queue one frame for transmit (Normal mode only). waitMs: how long to wait
// for room in the TX queue (PC traffic waits, so a burst such as a firmware
// update is never dropped). Local command frames (FrcCan::LOCAL_CMD_ID) are
// handled here and never reach the bus.
bool send(const Frame &f, uint32_t waitMs = 0);

void setRxSink(RxSink sink);     // called from the CAN task for every RX frame

// Heartbeat control
void   setHbMode(HbMode m);
HbMode hbMode();
void   setHbVariant(uint8_t v);  // 0 / 1, see FrcCan::buildRioHeartbeat
uint8_t hbVariant();
void   setRunHeld(bool held);    // from the UI (Auto mode)
void   hostKeepAlive();          // any PC command calls this (deadman refresh)
void   hostEnable(bool en);      // Host mode: request enabled
bool   heartbeatEnabledNow();    // what the last heartbeat said
bool   foreignRioSeen();         // a real roboRIO heartbeat in the last 1 s

// Periodic slots for replay experiments (deadman-guarded like Host mode).
constexpr uint8_t PERIODIC_SLOTS = 8;
bool setPeriodic(uint8_t slot, uint16_t periodMs, const Frame &f);
void clearPeriodic(uint8_t slot);   // slot 0xFF = all

// Talon FX discovery: bitmask of device numbers heard in the last 2 s.
uint64_t talonsSeen();

// Motor demand for UI slot 0..2 (M1..M3). duty -1..+1. The CAN task maps the
// slot to the Nth Talon FX found (ascending ID) and sends it every 10 ms.
void setMotorDemand(uint8_t slot, float duty, bool brake);
// PC test demand for slot 0..2: overrides the UI for holdMs (max 1000 ms),
// so it stops on its own if the PC goes quiet. Still needs an enabled
// heartbeat (e.g. console "!en 1").
void setTestDemand(uint8_t slot, float duty, uint32_t holdMs);

// PC/test control in any mode (same deadman rules as setTestDemand).
enum class Ctl : uint8_t { Duty, Voltage, Velocity, Position, MotionMagic, MMVelocity };
// MMVelocity: value = rot/s, vel = ramp acceleration rot/s^2 (2026; 2025 gets plain Velocity).
// vel: Position only, the setpoint's velocity (rot/s) for the feedforward.
// ff:  extra feedforward volts (2026 Velocity / Position / MotionMagic), e.g.
//      gravity worked out by the PantTester. MotionMagic is 2026-only: on a
//      2025 motor nothing is sent (use Position with your own profile).
void testCommandInfo(uint8_t slot, char *b, size_t n);   // debug: the live test command
void setTestControl(uint8_t slot, Ctl mode, float value, uint8_t pidSlot, uint32_t holdMs,
                    float vel = 0.0f, float ff = 0.0f);

// Travel window for the slot's own motor, in its position units: while on,
// every command carries the Talon's LimitForwardMotion / LimitReverseMotion
// flags once the position (or where it will be 30 ms ahead) is past hi / lo.
// Nothing is written to the motor's settings. 2026 firmware only.
void setTravelLimits(uint8_t slot, bool on, float lo = 0.0f, float hi = 0.0f);
uint32_t travelLimitHits(uint8_t slot);   // commands sent with a limit flag (debug)

// Write config params (gains, set position) to the Talon on UI slot 0..2.
// Blocks the caller (never the CAN task) until the Talon answers or
// timeoutMs passes. Returns 0 on success, <0 on error:
//   -1 bad args / busy, -2 no Talon on that slot, -3 no flow control,
//   -4 no reply, -5 unexpected reply (code in *reply).
struct ConfigParam { uint16_t id; uint32_t raw; };
inline ConfigParam cfgFloat(uint16_t id, float v) { ConfigParam p; p.id = id; memcpy(&p.raw, &v, 4); return p; }
int configWrite(uint8_t slot, const ConfigParam *params, uint8_t n,
                uint32_t timeoutMs = 500, uint8_t *reply = nullptr);

// Same, addressed by CAN ID (any Talon on the bus, on a slot or not).
int configWriteDev(int devId, const ConfigParam *params, uint8_t n,
                   uint32_t timeoutMs = 500, uint8_t *reply = nullptr);
inline ConfigParam cfgInt(uint16_t id, int32_t v) { ConfigParam p; p.id = id; p.raw = (uint32_t)v; return p; }

// Raw request on the config channel (ISO-TP, any length both ways). Returns
// 0 when the reply SID is the request SID + 0x40; codes as configWrite.
int request(int devId, const uint8_t *msg, uint16_t len, uint8_t *resp = nullptr,
            uint16_t respMax = 0, uint16_t *respLen = nullptr, uint32_t timeoutMs = 500);
int blink(int devId);                  // LED blinks for a few seconds
int factoryDefault(int devId);         // all configs back to factory values
// New CAN ID (0..62). -6 = that ID is taken. Slots that meant the motor are
// pinned to the new ID.
int setDeviceId(int devId, int newId);
// Read the device's config table and pick out ids[] (raw 32-bit values;
// floats as bits). Returns how many were found, or <0 on error.
int readConfigs(int devId, const uint16_t *ids, uint32_t *raw, bool *found, uint8_t n);
inline float rawToFloat(uint32_t r) { float f; memcpy(&f, &r, 4); return f; }

// Followers: slot follows leaderSlot (-1 = none), opposed = turns the other
// way. Uses the Talon's Follower request (2026 firmware) or mirrors the
// leader's duty/voltage/velocity. Saved in flash.
void setFollower(uint8_t slot, int leaderSlot, bool opposed);
int  followerOf(uint8_t slot, bool *opposed = nullptr);

// Protocol year of the Talon on UI slot 0..2 (detected from its status frames).
Kraken::Proto slotProto(uint8_t slot);
// Last rotor position (rotations) reported by the Talon on UI slot 0..2.
float slotPosition(uint8_t slot);
// Year-aware helpers: gains = kP, kI, kD, kS, kV, kA, kG (first n of them)
// for PID slot pidSlot; setPosition sets the rotor position (e.g. 0 = zero).
int writeGains(uint8_t slot, uint8_t pidSlot, const float *gains, uint8_t n, uint8_t *reply = nullptr);
int setPosition(uint8_t slot, float rotations);
int  slotDeviceId(uint8_t slot);    // device on the slot if on the bus now, else -1
// Rotor velocity (rot/s) from the same status frame as the position.
float slotVelocity(uint8_t slot);
// Current, supply voltage, temperatures and fault bits (2026 firmware only;
// false if none heard in the last 1.5 s). elecMs/faultMs = 0 when stale.
bool slotElec(uint8_t slot, Kraken::Elec &e);
bool deviceElec(int devId, Kraken::Elec &e);
// Ask the Talon on `slot` to send its current/temp frame every elecMs and its
// fault frame every faultMs (not saved in the motor). 2026 firmware only.
int  setStatusRates(uint8_t slot, uint16_t elecMs, uint16_t faultMs);

// Slot assignment: each slot (M1-M3) means one CAN ID, chosen by the user
// (new-motor popup, CAN bus page) and saved in flash; no auto-filling.
// pinSlot(slot, -1) = free the slot. Each ID's last slot is remembered.
int  slotAssignedId(uint8_t slot);  // device the slot means, present or not (-1 none)
bool slotPinned(uint8_t slot);
void pinSlot(uint8_t slot, int devId);
int  deviceHistory(int devId);      // slot the ID was last given (-1 never)
// Lowest Talon on the bus now that no slot means, not in `ignore`, identified,
// and back on the bus for at least minAgeMs. -1 = none.
int  unassignedTalon(uint64_t ignore, uint32_t minAgeMs);
int  deviceSlot(int devId);         // slot 0..2 a device is on, or -1
Kraken::Proto deviceProto(int devId);
bool devicePresent(int devId);

// Timed samples of one device's position/velocity status frame, taken in the
// CAN task as each frame arrives (auto-tune fits a model to them).
struct Sample { uint32_t us; float pos, vel; };
void watchDevice(int devId);            // -1 = off; clears the buffer
int  takeSamples(Sample *out, int max); // oldest first; 128 kept

// Robot CAN check (listen-only): every FRC device heard since resetRobotStats.
struct DevInfo {
  uint8_t  type, mfr, num;         // FRC device type, manufacturer, device number
  uint32_t firstMs, lastMs, lostAtMs, lastDropMs;
  uint16_t drops;                  // came back after going silent, or a gap > 5x its usual
  float    rate;                   // frames/s (0 while lost)
  bool     lost;                   // silent > 10x its usual gap (at least 0.5 s)
};
struct BusHealth {
  float    loadPct, errPerS;
  uint8_t  tec, rec, state;
  bool     rio, rioEnabled, rioWatchdog;   // real roboRIO heartbeat (last 1 s)
  uint32_t rioAgeMs;
};
void resetRobotStats();
int  robotDevices(DevInfo *out, int max);   // also updates lost flags, rates, load
BusHealth robotHealth();

Stats stats();

} // namespace Can

#endif
