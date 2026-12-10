#ifndef FRC_CAN_H
#define FRC_CAN_H

// ============================================================================
// FRC CAN conventions (public spec: docs.wpilib.org "FRC CAN Device
// Specifications") plus the CTRE Talon FX / Kraken pieces we know or are
// still learning.
//
// 29-bit extended ID:  [28..24] device type   (5 bits)
//                      [23..16] manufacturer  (8 bits)
//                      [15..6]  API           (10 bits: 6-bit class + 4-bit index)
//                      [5..0]   device number (6 bits, the "CAN ID" set in Tuner)
// ============================================================================

#include <Arduino.h>
#include <string.h>

namespace FrcCan {

// Device types
constexpr uint8_t DT_BROADCAST        = 0;
constexpr uint8_t DT_ROBOT_CONTROLLER = 1;
constexpr uint8_t DT_MOTOR_CONTROLLER = 2;
constexpr uint8_t DT_GYRO             = 4;
constexpr uint8_t DT_ENCODER          = 7;
constexpr uint8_t DT_POWER_DIST       = 8;
constexpr uint8_t DT_FIRMWARE_UPDATE  = 31;

// Manufacturers
constexpr uint8_t MFR_BROADCAST = 0;
constexpr uint8_t MFR_NI        = 1;
constexpr uint8_t MFR_CTRE      = 4;
constexpr uint8_t MFR_REV       = 5;

inline uint32_t makeId(uint8_t devType, uint8_t mfr, uint16_t api, uint8_t dev) {
  return ((uint32_t)(devType & 0x1F) << 24) | ((uint32_t)mfr << 16) |
         ((uint32_t)(api & 0x3FF) << 6) | (uint32_t)(dev & 0x3F);
}
inline uint8_t  devTypeOf(uint32_t id) { return (id >> 24) & 0x1F; }
inline uint8_t  mfrOf(uint32_t id)     { return (id >> 16) & 0xFF; }
inline uint16_t apiOf(uint32_t id)     { return (id >> 6) & 0x3FF; }
inline uint8_t  devNumOf(uint32_t id)  { return id & 0x3F; }

// ---------------------------------------------------------------------------
// roboRIO universal heartbeat: ext ID 0x01011840 (Robot Controller, NI, API
// 0x061, device 0), 8 bytes, every 20 ms. Devices treat the robot as disabled
// if it stops for 100 ms. Motor controllers run only while "System watchdog"
// is set. CTRE devices that have been on an FRC robot are "FRC locked": they
// only enable from this heartbeat.
//
// WPILib documents the payload as a packed little-endian uint64 bitfield:
//   bits 0-7 match time, 8-17 match number, 18-22 replay, 23 FTC override,
//   24 red alliance, 25 ENABLED, 26 auto, 27 test, 28 SYSTEM WATCHDOG,
//   29-31 tournament type, 32-37 year, 38-41 month, 42-46 day, 47-52 sec,
//   53-58 min, 59-63 hour.
// variant 0 = that layout (enabled = data[3] bit 1, watchdog = data[3] bit 4).
// variant 1 = the same 64-bit value byte-swapped, in case the wire order is
//             the other way round (enabled = data[4] bit 1, watchdog = bit 4).
// ---------------------------------------------------------------------------
constexpr uint32_t RIO_HEARTBEAT_ID = 0x01011840;

inline void buildRioHeartbeat(uint8_t out[8], bool enabled, uint8_t variant) {
  uint64_t v = 0;
  if (enabled) {
    v |= (1ULL << 25);   // Enabled
    v |= (1ULL << 28);   // System watchdog (this is what actually enables motors)
  }
  for (int i = 0; i < 8; i++) {
    uint8_t b = (uint8_t)(v >> (8 * i));
    if (variant == 0) out[i] = b;         // little-endian
    else              out[7 - i] = b;     // byte-swapped
  }
}

// FRC broadcast "Disable" (device type 0, manufacturer 0, API 0): all devices
// should disable immediately.
constexpr uint32_t BROADCAST_DISABLE_ID = 0x00000000;

// ---------------------------------------------------------------------------
// Local command "frame". A frame sent from the PC with this ext ID is never put
// on the bus; the PantTester treats it as a command. This lets a Linux host
// that drives the board as a plain slcan adapter (slcand + Phoenix 6) still
// switch the spoofed heartbeat on/off with `cansend can0 1F5A7E00#01`.
//   data[0] = 0x00 heartbeat off (send nothing)
//             0x01 heartbeat ENABLED while these keep coming (500 ms deadman)
//             0x02 heartbeat sent, robot DISABLED
//             0x03 heartbeat follows the PantTester Run button (default)
//   data[1] = heartbeat payload variant (0/1), optional
// Device type 31 / manufacturer 0x5A is unused by FRC vendors.
// ---------------------------------------------------------------------------
constexpr uint32_t LOCAL_CMD_ID = 0x1F5A7E00;

} // namespace FrcCan

// ============================================================================
// CTRE Talon FX (Kraken X60/X44, Falcon 500) running Phoenix 6 firmware.
//
// CTRE does not publish the Phoenix 6 frame layout, and it changes with each
// season's firmware. Everything below was decoded from captures of Phoenix 6
// driving a Kraken X44 (2026-12-09, X:\_ai\MotorTester\can-bringup\logs):
//   Y2026: firmware 26.3.1.0 with Phoenix 6 26.3.1
//   Y2025: firmware 25.5.1.0 with Phoenix 6 25.4.2
// The factory firmware 24.50.2 sends the same status frames as Y2025, so it
// is probably Y2025-compatible too (not verified: every Phoenix version
// refuses to drive it, and no 24.x file exists for Kraken hardware vF).
//
// Which year a motor speaks is detected from its status frames: Y2026 sends
// API 0x0B1..0x0BB, Y2025 sends 0x119..0x123 (same layouts, shifted +0x68).
//
// Frames: device type 2, CTRE, API per table, device = Talon CAN ID, 8 bytes,
// payload a little-endian uint64.
//
//                      Y2026                         Y2025
// NeutralOut / Coast   0x073  d0=00 / 04             0x0D3  same
// StaticBrake          0x074  d0=08                  0x0D4  same
// DutyCycleOut         0x075  s25@12, x16384         0x0D5  s12@48, x1023
// VoltageOut           0x076  s25@12, mV             0x0D6  s12@48, 10 mV
// VelocityVoltage      0x07C  s25@12, x2048 rot/s    0x0DC  s21@13, x128 rot/s
// PositionVoltage      0x079  s25@12, x2048 rot      0x0D9  s21@13, x128 rot
// MotionMagicVoltage   0x07F  pos s25@12 x2048       (Y2026 only so far)
// MotionMagicVelocity  0x082  vel s25@12 x2048, accel u14@37 x4 (0 = config)
// MotionMagicExpo      0x085  pos s25@12 x2048
// Follower             0x087  leader id @14, bit12 opposed, bit13 strict
// Extra fields (Y2026, phoenix_mm_capture.py 2026-12-09):
//   FeedForward volts  s13@51, 0.02 V/count (Velocity/Position/MM*)
//   VelocityVoltage    accel u14@37 x4 rot/s^2
//   PositionVoltage    velocity s14@37 x16 rot/s
//   Flag bits          3 brake-override, 4 ignore soft limits, 5 ignore hw
//                      limits, 6 limit fwd motion, 7 limit rev motion
// Status period        config record 0x3DF: u16 0x0047 (pos/vel frame
//                      0x0B7) + u16 period ms (4 = 250 Hz, 20 = 50 Hz)
// PID slot bits        10..11                        6..7
// EnableFOC bit        9 (Phoenix sets it)           8
// Brake-at-neutral     3 (OverrideBrakeDurNeutral)   3
// Status: speed        0x0B1                         0x119
// Status: position     0x0B7  s26@22 /2048 rot       0x11F  same layout
// Config header byte 2 0x13                          0x0D
// Gains slot0 kP..kG   0x755..0x75B (+8 per slot)    0x853..0x859 (+8)
// Set rotor position   0x3E0 (float rot)             0x3F8
// Enable frame d0      0x34 | enabled                0x32 | enabled
//
// Electrical / fault status (Y2026 only; phoenix_status_capture.py 12-09,
// can-bringup/status_decode.py, exact against Phoenix 6 26.3.1):
//   0x0B5 (default 4 Hz)  stator current s15@0 x0.02 A, supply current
//                         s15@15 x0.02 A, supply voltage u10@30 x0.025 + 4 V,
//                         device temp u8@40, processor temp u8@48,
//                         ancillary temp u8@56 (deg C)
//   0x0B1 (100 Hz)        torque current s16@48 x0.01 A
//   0x11D (~5 Hz)         fault field u32@0, sticky fault field u32@32.
//                         Bits seen: 8 supply current limit, 9 stator current
//                         limit, 11 remote sensor invalid (CANcoder missing),
//                         14 forward soft limit, 15 reverse soft limit,
//                         23 bridge brownout. Others not identified yet.
//   Status period codes for 0x3DF: 0x41 = 0x0B1, 0x45 = 0x0B5, 0x47 = 0x0B7,
//   0x48 = 0x0B8, 0xAD = 0x11D. Not saved: back to the defaults when the
//   motor powers up. 0x7AA (int 0) = clear sticky faults.
//
// The Talon drops to neutral if control frames stop (Phoenix sends ~100 Hz).
//
// Config writes (gains, set position): ISO-TP on API 0x1F0 (request) /
// 0x1F1 (reply) in both years, device = Talon CAN ID, padding 0xAA. Message
// = C5 06 <hdr2> 00 00 00, then entries [param id u16 LE][value 4 bytes LE,
// float32 for gains]. The Talon answers 02 05 06 when done. Phoenix only
// sends the params that changed.
//
// The same channel takes UDS-like services (positive reply = SID + 0x40),
// captured from Tuner X 2026.4.2 and replayed with cansend on Y2026
// (2026-12-09, can-bringup/logs/20261209-0540-tunerx-capture.log):
//   Blink LED          04 BD 03 00 03        -> 01 FD
//   Set CAN ID         04 BD 00 <id> FF      -> 01 FD (sent to the old ID)
//   Factory default    02 C5 01              -> 02 05 01
//   Read all configs   02 C5 02              -> multi-frame 05 02 13 00 00 00
//                                               + 100 records (answer FC 30 00 00)
//   Read device state  02 C5 07              -> 05 07 13 ... (license, enable,
//                                               LED colors, fault counters)
//   Write configs      C5 06 ...             -> 02 05 06 (above)
// Tuner X goes through its diag server on API 0x3E4/0x3E5 (device bits 6)
// with the same payloads, plus 02 3E 00 tester-present polling.
//
// Config param IDs (Y2026) are Phoenix 6 SpnValue numbers (phoenix6 26.3.1,
// can-bringup/spn_value_phoenix6.py); the full list with factory defaults is
// can-bringup/logs/config_dump_named.txt. Y2025 IDs are offset (gains
// 0x853 = 0x755 + 0xFE): verify before using any other Y2025 ID.
//   0x76D Inverted (0 CCW+, 1 CW+)       0x770 NeutralMode (0 coast, 1 brake)
//   0x771 DutyCycleNeutralDeadband       0x776/0x777 peak fwd/rev duty (1/-1)
//   0x772 stator limit A (120)           0x773 stator limit enable (1)
//   0x774 supply limit A (70)            0x775 supply limit enable (1)
//   0x7C8 supply lower limit A (40)      0x7C9 supply lower time s (1)
//   0x778/0x779 peak fwd/rev volts (16/-16)
//   0x77A/0x77B peak fwd/rev torque A (800/-800)
//   0x77E SensorToMechanismRatio (1)     0x77F RotorToSensorRatio (1)
//   0x780 FeedbackSensorSource           0x878 VelocityFilterTimeConstant
//   0x782/0x783 duty/voltage open-loop ramp s
//   0x785/0x786 duty/voltage closed-loop ramp s
//   0x78B/0x791 fwd/rev hardware limit enable (1)
//   0x794/0x795 fwd/rev soft limit enable  0x796/0x797 thresholds (rot)
//   0x798 MM cruise rot/s  0x799 MM accel rot/s^2  0x79A MM jerk rot/s^3
//   0x79B/0x79C MM Expo kV (0.12) / kA (0.1)
//   0x76F beep on boot (1)   0x801 beep on config (1)   0x7C1 ContinuousWrap
//   Slot0 kP..kG 0x755..0x75B, kGType 0x75C, kSSign 0x842; slot1 0x75D..,
//   slot2 0x765..
//
// Enable: besides the roboRIO heartbeat, Phoenix on a non-roboRIO host sends
// ext ID 0x000401BF every ~20 ms: <d0> 00 80 00 00 00 00 00.
// ============================================================================
namespace Kraken {

inline bool isTalonFxFrame(uint32_t id) {
  return FrcCan::devTypeOf(id) == FrcCan::DT_MOTOR_CONTROLLER &&
         FrcCan::mfrOf(id) == FrcCan::MFR_CTRE;
}

constexpr bool CONTROL_KNOWN = true;

enum class Proto : uint8_t { Unknown = 0, Y2025, Y2026 };

struct ProtoInfo {
  uint16_t apiNeutral, apiBrake, apiDuty, apiVoltage, apiVelocity, apiPosition;
  uint16_t apiStatusSpeed, apiStatusPos;
  uint8_t  cfgHdr2;
  uint16_t gainBase, paramSetPos;
  uint8_t  enableBase;
};
constexpr ProtoInfo P2026 = {0x073, 0x074, 0x075, 0x076, 0x07C, 0x079, 0x0B1, 0x0B7, 0x13, 0x755, 0x3E0, 0x34};
constexpr ProtoInfo P2025 = {0x0D3, 0x0D4, 0x0D5, 0x0D6, 0x0DC, 0x0D9, 0x119, 0x11F, 0x0D, 0x853, 0x3F8, 0x32};
inline const ProtoInfo &info(Proto p) { return p == Proto::Y2025 ? P2025 : P2026; }

// Year from a received status frame's API, or Unknown.
// Only the speed and position status frames count: a 2026 Kraken also sends
// API 0x11D (~5 Hz, seen 12-09), inside the 2025 status range, and taking the
// range as a whole flipped its year to 2025 for a moment every time.
inline Proto protoFromStatusApi(uint16_t api) {
  if (api == P2026.apiStatusSpeed || api == P2026.apiStatusPos) return Proto::Y2026;
  if (api == P2025.apiStatusSpeed || api == P2025.apiStatusPos) return Proto::Y2025;
  return Proto::Unknown;
}
inline const char *protoName(Proto p) {
  return p == Proto::Y2026 ? "2026" : p == Proto::Y2025 ? "2025" : "?";
}

constexpr uint16_t API_CONFIG_REQ  = 0x1F0;
constexpr uint16_t API_CONFIG_RESP = 0x1F1;
constexpr uint8_t  CONFIG_HDR_LEN  = 6;
inline void configHeader(Proto p, uint8_t out[6]) {
  out[0] = 0xC5; out[1] = 0x06; out[2] = info(p).cfgHdr2; out[3] = out[4] = out[5] = 0;
}
// Config param IDs (Y2026 = Phoenix 6 SpnValue numbers). Booleans and enums
// are int32, everything else float32.
namespace Cfg {
  constexpr uint16_t INVERTED        = 0x76D;   // 0 CCW+, 1 CW+
  constexpr uint16_t NEUTRAL_MODE    = 0x770;   // 0 coast, 1 brake
  constexpr uint16_t STATOR_LIMIT    = 0x772;
  constexpr uint16_t STATOR_LIMIT_EN = 0x773;
  constexpr uint16_t SUPPLY_LIMIT    = 0x774;
  constexpr uint16_t SUPPLY_LIMIT_EN = 0x775;
  constexpr uint16_t PEAK_FWD_DUTY   = 0x776;
  constexpr uint16_t PEAK_REV_DUTY   = 0x777;
  constexpr uint16_t PEAK_FWD_V      = 0x778;
  constexpr uint16_t PEAK_REV_V      = 0x779;
  constexpr uint16_t SENSOR_TO_MECH  = 0x77E;
  constexpr uint16_t ROTOR_TO_SENSOR = 0x77F;
  constexpr uint16_t FB_SOURCE       = 0x780;   // 0 rotor, 1 remote CANcoder
  constexpr uint16_t FB_REMOTE_ID    = 0x781;
  constexpr uint16_t FAULT_NO_REMOTE = 0x2765;  // FAULT_TALONFX_MISSING_REMOTE_SENSOR (readable like a config)
  constexpr uint16_t MM_CRUISE       = 0x798;   // MotionMagicCruiseVelocity rot/s
  constexpr uint16_t MM_ACCEL        = 0x799;   // MotionMagicAcceleration rot/s^2
  constexpr uint16_t MM_JERK         = 0x79A;   // MotionMagicJerk rot/s^3 (0 = trapezoid)
  constexpr uint16_t FWD_SOFT_EN     = 0x794;
  constexpr uint16_t REV_SOFT_EN     = 0x795;
  constexpr uint16_t FWD_SOFT_TH     = 0x796;
  constexpr uint16_t REV_SOFT_TH     = 0x797;
  constexpr uint16_t STATUS_PERIOD   = 0x3DF;   // int: u16 frame code | u16 period ms << 16
  constexpr uint16_t CLEAR_STICKY    = 0x7AA;   // int 0
}

// Service requests on the config channel (payloads, see header comment).
constexpr uint8_t SVC_BLINK[]    = {0xBD, 0x03, 0x00, 0x03};
constexpr uint8_t SVC_FACTORY[]  = {0xC5, 0x01};
constexpr uint8_t SVC_READ_CFG[] = {0xC5, 0x02};

// Follower (Y2026 only): API 0x087, leader CAN ID at bit 14, bit 12 = opposed.
constexpr uint16_t API_FOLLOWER_2026 = 0x087;
inline void buildFollower(uint8_t dev, uint8_t leader, bool opposed, uint32_t &id, uint8_t &len, uint8_t data[8]) {
  id = FrcCan::makeId(FrcCan::DT_MOTOR_CONTROLLER, FrcCan::MFR_CTRE, API_FOLLOWER_2026, dev);
  len = 8;
  uint64_t v = ((uint64_t)(leader & 0x3F) << 14) | (opposed ? (1ULL << 12) : 0);
  for (int i = 0; i < 8; i++) data[i] = (uint8_t)(v >> (8 * i));
}

enum Gain : uint8_t { KP = 0, KI, KD, KS, KV, KA, KG };
inline uint16_t gainParam(Proto p, uint8_t pidSlot, Gain g) {
  return (uint16_t)(info(p).gainBase + 8 * pidSlot + g);
}

constexpr uint32_t ENABLE_ID = 0x000401BF;
inline void buildEnable(Proto p, uint8_t out[8], bool enabled) {
  const uint8_t d[8] = {(uint8_t)(info(p).enableBase | (enabled ? 1 : 0)), 0x00, 0x80, 0, 0, 0, 0, 0};
  memcpy(out, d, 8);
}

inline void put64(uint8_t out[8], uint64_t v) { for (int i = 0; i < 8; i++) out[i] = (uint8_t)(v >> (8 * i)); }
inline uint64_t get64(const uint8_t in[8], uint8_t len) {
  uint64_t v = 0; for (int i = 0; i < len && i < 8; i++) v |= (uint64_t)in[i] << (8 * i); return v;
}
inline int32_t clampI(float x, int32_t lim) {
  if (x > (float)lim) return lim;
  if (x < -(float)lim) return -lim;
  return (int32_t)x;
}

// 2026: signed 25-bit output at bit 12, FOC bit 9, PID slot bits 10..11.
inline uint64_t pack26(int32_t value, uint8_t pidSlot, bool brakeOverride) {
  return ((uint64_t)((uint32_t)value & 0x1FFFFFFu) << 12) | (1ULL << 9) |
         ((uint64_t)(pidSlot & 3) << 10) | (brakeOverride ? (1ULL << 3) : 0);
}
// 2025 open loop: signed 12-bit at bit 48, FOC bit 8.
inline uint64_t pack25open(int32_t value, bool brakeOverride) {
  return ((uint64_t)((uint32_t)value & 0xFFFu) << 48) | (1ULL << 8) | (brakeOverride ? (1ULL << 3) : 0);
}
// 2025 closed loop: signed 21-bit at bit 13, FOC bit 8, PID slot bits 6..7.
inline uint64_t pack25closed(int32_t value, uint8_t pidSlot) {
  return ((uint64_t)((uint32_t)value & 0x1FFFFFu) << 13) | (1ULL << 8) | ((uint64_t)(pidSlot & 3) << 6);
}

inline uint32_t ctlId(Proto p, uint16_t api, uint8_t dev) {
  (void)p;
  return FrcCan::makeId(FrcCan::DT_MOTOR_CONTROLLER, FrcCan::MFR_CTRE, api, dev);
}

// Duty (-1..+1). At zero output, brake=true holds in brake (DutyCycleOut with
// OverrideBrakeDurNeutral), brake=false sends CoastOut.
inline bool buildDutyCycle(Proto p, uint8_t dev, float duty, bool brake,
                           uint32_t &id, uint8_t &len, uint8_t data[8]) {
  if (duty > 1.0f) duty = 1.0f;
  if (duty < -1.0f) duty = -1.0f;
  const ProtoInfo &pi = info(p);
  len = 8;
  int32_t out = (p == Proto::Y2025) ? (int32_t)(duty * 1023.0f) : (int32_t)(duty * 16384.0f);
  if (out == 0 && !brake) {
    id = ctlId(p, pi.apiNeutral, dev);
    memset(data, 0, 8);
    data[0] = 0x04;   // CoastOut
    return true;
  }
  id = ctlId(p, pi.apiDuty, dev);
  put64(data, p == Proto::Y2025 ? pack25open(out, out == 0 && brake) : pack26(out, 0, out == 0 && brake));
  return true;
}

inline void buildVoltage(Proto p, uint8_t dev, float volts, uint32_t &id, uint8_t &len, uint8_t data[8]) {
  if (volts > 16.0f) volts = 16.0f;
  if (volts < -16.0f) volts = -16.0f;
  id = ctlId(p, info(p).apiVoltage, dev); len = 8;
  // 0 V brakes (OverrideBrakeDurNeutral) whatever the neutral mode: a test
  // run that stops must stop, not coast through the mechanism's end.
  const bool brk = fabsf(volts) < 0.001f;
  put64(data, p == Proto::Y2025 ? pack25open((int32_t)(volts * 100.0f), brk)
                                : pack26((int32_t)(volts * 1000.0f), 0, brk));
}

// Closed-loop velocity (rot/s) on PID slot pidSlot. Needs gains (kV, kP).
inline void buildVelocity(Proto p, uint8_t dev, float rps, uint8_t pidSlot,
                          uint32_t &id, uint8_t &len, uint8_t data[8]) {
  if (rps > 512.0f) rps = 512.0f;
  if (rps < -512.0f) rps = -512.0f;
  id = ctlId(p, info(p).apiVelocity, dev); len = 8;
  put64(data, p == Proto::Y2025 ? pack25closed((int32_t)(rps * 128.0f), pidSlot)
                                : pack26((int32_t)(rps * 2048.0f), pidSlot, false));
}

// Closed-loop position (rotations, +-8191) on PID slot pidSlot. Needs kP.
// vel = the setpoint's velocity (rot/s) for the slot's kV/kS feedforward
// (2026 only: s14 at bit 37, x16; a motion profile fills it in).
inline void buildPosition(Proto p, uint8_t dev, float rot, uint8_t pidSlot,
                          uint32_t &id, uint8_t &len, uint8_t data[8], float vel = 0.0f) {
  if (rot > 8191.0f) rot = 8191.0f;
  if (rot < -8191.0f) rot = -8191.0f;
  if (vel > 511.0f) vel = 511.0f;
  if (vel < -511.0f) vel = -511.0f;
  id = ctlId(p, info(p).apiPosition, dev); len = 8;
  uint64_t w = p == Proto::Y2025 ? pack25closed((int32_t)(rot * 128.0f), pidSlot)
                                 : pack26((int32_t)(rot * 2048.0f), pidSlot, false);
  if (p != Proto::Y2025) w |= (uint64_t)((uint32_t)(int32_t)lroundf(vel * 16.0f) & 0x3FFFu) << 37;
  put64(data, w);
}

// MotionMagicVoltage (2026 only): target position on the slot's profile
// (MotionMagicCruiseVelocity / Acceleration / Jerk configs) and gains.
constexpr uint16_t API_MOTION_MAGIC_2026 = 0x07F;
inline void buildMotionMagic(uint8_t dev, float rot, uint8_t pidSlot,
                             uint32_t &id, uint8_t &len, uint8_t data[8]) {
  if (rot > 8191.0f) rot = 8191.0f;
  if (rot < -8191.0f) rot = -8191.0f;
  id = ctlId(Proto::Y2026, API_MOTION_MAGIC_2026, dev); len = 8;
  put64(data, pack26((int32_t)(rot * 2048.0f), pidSlot, false));
}

// MotionMagicVelocityVoltage (2026 only): ramp to rps at accel rot/s^2 (in
// the request: 14 bits at bit 37, x4, kept under 2048 rot/s^2; 0 would mean the MotionMagicAcceleration
// config), on the slot's velocity gains. Jerk comes from the MM jerk config.
constexpr uint16_t API_MM_VELOCITY_2026 = 0x082;
inline void buildMMVelocity(uint8_t dev, float rps, float accel, uint8_t pidSlot,
                            uint32_t &id, uint8_t &len, uint8_t data[8]) {
  if (rps > 512.0f) rps = 512.0f;
  if (rps < -512.0f) rps = -512.0f;
  int32_t a = (int32_t)lroundf(fabsf(accel) * 4.0f);
  if (a < 1) a = 1;
  if (a > 0x1FFF) a = 0x1FFF;     // 16000 (4000 rot/s^2) was refused: likely signed 14 bits
  id = ctlId(Proto::Y2026, API_MM_VELOCITY_2026, dev); len = 8;
  put64(data, pack26((int32_t)(rps * 2048.0f), pidSlot, false) | ((uint64_t)a << 37));
}

// Arbitrary feedforward volts (2026 Velocity / Position / Motion Magic
// frames): signed 13 bits at bit 51, 0.02 V per count (+-81.9 V).
inline void addFeedForward(uint8_t data[8], float volts) {
  int32_t c = lroundf(volts / 0.02f);
  if (c > 4095) c = 4095;
  if (c < -4096) c = -4096;
  uint64_t w = get64(data, 8);
  w &= ~(0x1FFFULL << 51);
  w |= (uint64_t)((uint32_t)c & 0x1FFFu) << 51;
  put64(data, w);
}

// Rotor position (rotations) from the position status frame (both years).
inline float decodePosition(const uint8_t d[8], uint8_t len) {
  uint32_t raw = (uint32_t)((get64(d, len) >> 22) & 0x3FFFFFFu);
  int32_t v = (raw & 0x2000000u) ? (int32_t)raw - (1 << 26) : (int32_t)raw;
  return v / 2048.0f;
}

// Rotor velocity (rot/s): signed 21 bits at bit 0 of the same frame, x2048
// (+-512 rot/s). Found 12-09 (find_velocity.py); first read as 22 bits, which
// turned every negative speed into ~+1000 - checked at -2/-3 V on 12-09
// (raw 0x1F56BC = -21.2 rot/s; bit 21 stays 0).
inline float decodeVelocity(const uint8_t d[8], uint8_t len) {
  uint32_t raw = (uint32_t)(get64(d, len) & 0x1FFFFFu);
  int32_t v = (raw & 0x100000u) ? (int32_t)raw - (1 << 21) : (int32_t)raw;
  return v / 2048.0f;
}

// Electrical / fault status (Y2026, see header).
constexpr uint16_t API_STATUS_ELEC_2026   = 0x0B5;
constexpr uint16_t API_STATUS_TORQUE_2026 = 0x0B1;
constexpr uint16_t API_STATUS_FAULT_2026  = 0x11D;
constexpr uint8_t  PERIOD_CODE_ELEC  = 0x45;
constexpr uint8_t  PERIOD_CODE_FAULT = 0xAD;
namespace Fault {
  constexpr uint32_t SUPPLY_LIMIT  = 1u << 8;
  constexpr uint32_t STATOR_LIMIT  = 1u << 9;
  constexpr uint32_t REMOTE_SENSOR = 1u << 11;
  constexpr uint32_t FWD_SOFT      = 1u << 14;
  constexpr uint32_t REV_SOFT      = 1u << 15;
  constexpr uint32_t BROWNOUT      = 1u << 23;
  // Expected while limiting: not worth a message.
  constexpr uint32_t QUIET = SUPPLY_LIMIT | STATOR_LIMIT | FWD_SOFT | REV_SOFT;
}
inline int32_t sbits(uint64_t v, int start, int width) {
  uint32_t u = (uint32_t)((v >> start) & ((1ULL << width) - 1));
  return (u >> (width - 1)) ? (int32_t)u - (int32_t)(1u << width) : (int32_t)u;
}
struct Elec {
  float statorA, supplyA, supplyV, torqueA;
  float duty, motorV;                // output, from 0xB1 (duty -1..1, volts)
  int8_t tempDev, tempProc, tempAnc;
  uint32_t faults, sticky;
  uint32_t elecMs, faultMs, outMs;   // when last heard (millis), 0 = never
};
inline void decodeElec(const uint8_t d[8], Elec &e) {
  const uint64_t v = get64(d, 8);
  e.statorA = sbits(v, 0, 15) * 0.02f;
  e.supplyA = sbits(v, 15, 15) * 0.02f;
  e.supplyV = (float)((v >> 30) & 0x3FF) * 0.025f + 4.0f;
  e.tempDev = (int8_t)(v >> 40); e.tempProc = (int8_t)(v >> 48); e.tempAnc = (int8_t)(v >> 56);
}
inline float decodeTorque(const uint8_t d[8]) { return sbits(get64(d, 8), 48, 16) * 0.01f; }
// 0xB1 also carries the output: motor volts s14@0 x0.0025, duty s11@32 /1024
// (matched to Phoenix 26.3.1's MotorVoltage / DutyCycle, 12-10).
inline float decodeMotorV(const uint8_t d[8]) { return sbits(get64(d, 8), 0, 14) * 0.0025f; }
inline float decodeDuty(const uint8_t d[8])   { return sbits(get64(d, 8), 32, 11) / 1024.0f; }

} // namespace Kraken

#endif
