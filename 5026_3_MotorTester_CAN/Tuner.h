#ifndef TUNER_H
#define TUNER_H

// ============================================================================
// On-device "Tuner" screens (CAN builds): a handheld subset of Phoenix Tuner X
// for the Talon FX / Kraken on the selected motor column. Every page fits on
// the screen (no scrolling): yellow band = header with the motor's CAN ID,
// live position and velocity; blue band = 4 rows.
//
//   Long press (main screen)  -> open the Tuner for the highlighted motor
//   Long press (Tuner home)   -> back to the main screen
//   Up / down                 -> move between rows
//   Target row: left/right adjusts (hold to repeat, speeds up); click = 0;
//               push UP and hold = Run at the target, release = stop
//   Mode row:   left/right picks Duty / Voltage / Velocity / Position /
//               Shooter / A<->B; in the last two, click opens its page
//   Gains row:  click -> gains page (Velocity uses PID slot 0, Position slot 1)
//   Last row:   left/right picks Zero / Setup / Bus; click acts
//
//   Gains page: kP kI kD | kS kV | Save, up/down moves, left/right steps the
//               value, click Save writes them; long press = back, no save.
//   CAN bus page: every Talon FX heard, its firmware year and which motor
//               (M1-M3) it is. Resting on a row blinks that motor. Left/right
//               assigns it (auto, M1, M2, M3: saved); click = device page.
//   CAN bus page, last row: Robot CAN check (listen-only device health on a
//               robot's chain; TunerRobot.cpp).
//   Device page: Blink | Tune, CAN ID (left/right, click sets), Factory reset
//               (click twice), Bring-up guide.
//   Setup page: this motor's settings, read from the motor and written as
//               soon as they change: output limit, gear ratio, invert, brake,
//               follower; first row opens the bring-up guide.
//   Guide: the 5026 "How To Calibrate Mechanisms" steps, one per screen
//               (TunerGuide.cpp).
//   Shooter page: speed (hold up = spin; a feeder motor starts once the
//               wheel is at speed), feeder + duty, and per-shot stats found
//               from the speed dip: dip depth and recovery time, mean +- spread.
//   A<->B page: two taught positions (click = here, or left/right); hold up
//               = travel to the other one on a trapezoid profile the
//               PantTester generates (position + velocity feedforward).
//   Modes code: TunerModes.cpp.
//   Shot mode (Mode row = "Shot", click): templated shot with 3 knobs, an
//               event sequence, and a hit/miss coach. TunerShot.cpp.
//   QR: a double click on any page shows its code (team5026.com/go/pt-*
//               link, or the numbers as text on the guide's last step and the
//               auto-tune result); click or long press = back. TunerQr.cpp.
//               Clicks therefore act 0.35 s after release (waiting for a 2nd).
//   Auto-tune (Setup page, first row): creep both ways (kS, kG), three
//               voltage runs fitted to V = kS + kV v + kA a (+ kG), gains from
//               the model, a test move you rate slow / good / jumpy (kP x2 or
//               /2), and the change since this motor's last run. TunerAuto.cpp.
//
// An output limit is always on: a motor still at the factory peak (16 V) gets
// +-5 V the first time the Tuner sees it. The Target row shows "max 5V".
// ============================================================================

#include <Arduino.h>
#include <U8g2lib.h>
#include "uiState.h"
#include "Joystick.h"
#include "CanBus.h"
#include "TunerGfx.h"
class Preferences;

class Tuner {
public:
  Tuner(UiState &state, Joystick &joystick) : _s(state), _j(joystick) {}

  void begin();        // load saved settings
  void step();         // call every loop() after controller.step()
  bool active() const  { return _s.tunerOpen; }
  void draw(U8G2 &d);  // full frame (clear + send)
  static void setTrialFont(int i);   // dev: font trial
  void devHome(int item) { _devHome = (int8_t)(item + 1); }   // dev: carousel at item, no other input

  enum Mode : uint8_t { DUTY = 0, VOLTAGE, VELOCITY, POSITION, SHOOTER, AB, SHOT, MODE_COUNT };
  static constexpr int BASIC_MODES = 4;  // modes with a plain target value
  // Home carousel items: the modes, then Auto-tune, Setup. IT_PID and IT_CAN
  // are no longer on the ring (12-10: PID is a subpage of each tuning screen,
  // the motors are the bar above the ring) but keep their saved "seen" bits.
  enum Item : uint8_t { IT_PID = MODE_COUNT, IT_AUTO, IT_SETUP, IT_CAN, ITEM_COUNT };
  static constexpr int SEEN_BAR = 11;   // "seen" bit: the motor bar opened once (hint until then)
  static constexpr int GAIN_COUNT = 5;   // kP kI kD kS kV
  enum GuideStep : uint8_t { G_ID = 0, G_RESET, G_LINKS, G_LIMIT, G_RATIO, G_CHECK, G_DIR, G_KIND, G_COUNT };
  float    _gAmps = 30;           // bring-up current limit being chosen
  enum PidCell : uint8_t { PC_KP = 0, PC_KI, PC_KD, PC_KS, PC_KV, PC_KG, PC_CRUISE, PC_ACCEL, PC_NONE };

private:
  enum Page : uint8_t { HOME, GAINS, BUS, DEVICE, SETUP, GUIDE, SHOOT, ABPAGE, AUTO, QR, ROBOT, SHOTP, RUNP, NEWM, MOTORS, PTS, NUM, GEAR, LEARN };
  enum HomeRow : uint8_t { ROW_TARGET = 0, ROW_MODE, ROW_GAINS, ROW_TOOLS, HOME_ROWS };

  // The motor's own settings (read from it, cached per slot).
  struct MotorSetup {
    int8_t dev = -1;              // device these were read from (-1 = not read)
    int8_t tried = -1;            // device last tried (don't retry a failed read every loop)
    float  limitV = 16.0f;        // peak forward volts (reverse = -limitV)
    float  ratio = 1.0f;          // motor rotations per mechanism rotation (total)
    bool   inverted = false, brake = false;
    uint8_t fbSrc = 0, fbId = 0;  // FeedbackSensorSource (0 rotor, 1 remote CANcoder), its ID
    float  s2m = 1.0f;            // SensorToMechanismRatio as on the motor
    float  stator = 0;            // stator current limit, amps (0 = off / unknown)
  };
  // Gear ratio as tooth stages (motor side -> mechanism side). Kept per slot.
  struct GearCfg { uint8_t n = 0, pad[3] = {0, 0, 0}; float in[4] = {0}, out[4] = {0}; };
  GearCfg _gear[MOTOR_COUNT];
  uint8_t _grRow = 0, _grCol = 0;
  float   _grTmpIn = 0;
  float gearTotal() const;
  void openGear();
  void stepGear(const JoyDirs &d);
  void drawGear(U8G2 &d);
  void gearHeader(U8G2 &d);
  int  writeRatio(float total);

  struct MotorCfg {
    uint8_t mode = DUTY;
    float   target[BASIC_MODES] = {0.10f, 1.0f, 5.0f, 1.0f};   // size kept: saved blob
    float   gains[2][GAIN_COUNT] = {{0.1f, 0, 0, 0, 0.12f}, {1.5f, 0, 0.02f, 0, 0}};
  };

  // Prototype modes' settings (saved as "x0".."x2").
  struct ModeCfg {
    float  shootRps = 40.0f;      // shooter speed
    int8_t feedSlot = -1;         // feeder motor slot (-1 none)
    float  feedDuty = 0.5f;       // feeder duty once the wheel is ready
    float  a = 0.0f, b = 2.0f;    // A <-> B positions (rotations)
    float  abVel = 5.0f;          // A <-> B cruise speed (rot/s); 0.25 s to reach it
    float  spinUpS = 0.0f;        // shooter: 0 = full power to speed, else ramp (Motion Magic Velocity) over this many s
  };
  struct Stat {                   // running mean / spread (Welford)
    int n = 0; float mean = 0, m2 = 0;
    void add(float x) { n++; float d = x - mean; mean += d / n; m2 += d * (x - mean); }
    float sd() const { return n > 1 ? sqrtf(m2 / (n - 1)) : 0.0f; }
  };

  UiState  &_s;
  Joystick &_j;

  MotorCfg _cfg[MOTOR_COUNT];
  ModeCfg  _mcfg[MOTOR_COUNT];
  uint8_t  _mRow = 0;             // mode page row
  bool     _wasRunning = false;
  // Shooter
  bool     _ready = false, _feedOn = false, _shotOn = false;
  uint32_t _bandMs = 0, _shotMs = 0;
  float    _shotMin = 0;
  Stat     _dip, _rec;            // dip depth (%), recovery time (s)
  // A <-> B profile
  uint8_t  _abGoal = 1;           // 0 = going to A, 1 = to B
  bool     _abArrived = false;
  float    _pSet = 0, _pVel = 0;
  uint32_t _pMs = 0;
  uint8_t  _slot = 0;             // UI motor slot (0..2) being tuned
  Page     _page = HOME;
  uint8_t  _row = ROW_TARGET;
  uint8_t  _toolCol = 0;          // last row: 0 = Zero, 1 = Setup, 2 = Bus
  MotorSetup _setup[MOTOR_COUNT];
  // Device page
  int8_t   _devId = -1;           // device shown
  uint8_t  _dRow = 0, _dCol = 0;
  int8_t   _newId = 0;
  uint32_t _resetArmMs = 0;       // factory reset needs a second click within 3 s
  // CAN bus page: blink the row the cursor rests on
  int8_t   _blinkSel = -1;
  uint32_t _bSelMs = 0;
  // Setup page
  uint8_t  _sRow = 0, _sCol = 0, _sTop = 0;   // _sTop: first row's cell (guide / auto-tune)
  // Auto-tune (TunerAuto.cpp)
  struct AutoRun { float kS = 0, kV = 0, kA = 0, kG = 0; uint8_t valid = 0; };
  AutoRun  _arun[MOTOR_COUNT];    // last saved run per motor (Preferences "a0".."a2")
  uint8_t  _aPhase = 0, _aCol = 0, _aSub = 0, _aRun = 0;
  bool     _aEnds = false, _aLost = false;
  float    _aLo = 0, _aHi = 0, _aV = 0, _aUp = NAN, _aDn = NAN, _aP0 = 0, _aDir = 1, _aSet = 0;
  uint32_t _aT0 = 0, _aChkMs = 0;
  float    _aChkV = 0;            // speed at the last steadiness check
  double   _aSum[6] = {0};        // least squares: vv va aa yv ya, sum sgn(v) a
  float    _aSsX[3] = {0}, _aSsY[3] = {0};   // each run's steady speed and volts (minus gravity)
  uint8_t  _aSsOk = 0;            // runs that reached a steady speed (bit per run)
  int      _aN = 0;
  Can::Sample _aHist[3]; int _aHistN = 0;
  float    _aKs = 0, _aKg = 0, _aKv = 0, _aKa = 0, _aKpV = 0, _aKpP = 0, _aKdP = 0;
  // Guide
  uint8_t  _gStep = 0, _gSel = 3, _gCol = 0;
  float    _gVal = 0;             // value being edited on the step (ID, volts, ratio)
  float    _gPos0 = 0;            // position when the step started / the stick was pushed
  int8_t   _gDir = 0;             // stick direction driving now
  uint32_t _gHeldMs = 0;          // when the stick went to _gDir
  bool     _gAnyDrive = false;    // guide asked to drive this step
  Can::Ctl _gCtl = Can::Ctl::Voltage;
  float    _gCmd = 0;
  uint8_t  _gPid = 0;
  uint8_t  _gRow = 0;             // (old gains page item; unused)
  // PID page (12-10): opened from the screen it tunes, shows every value it
  // uses. Left column feedback (kP kI kD), right feedforward (kS kV kG), last
  // row the Motion Magic profile (Go to a spot only). Click = adjust.
  enum PidCtx : uint8_t { PIDC_VEL = 0, PIDC_POS, PIDC_PTS };
  uint8_t  _pidCtx = PIDC_VEL, _pidR = 0, _pidC = 0;
  bool     _pidAdj = false;       // adjusting the chosen cell (up/down steps it)
  float    _pidWas = 0;           // its value before (long press puts it back)
  Page     _pidBack = HOME;
  void  openPid(uint8_t ctx);
  uint8_t pidCellAt(int r, int c) const;
  float *pidVal(uint8_t cell);
  void  pidChanged(uint8_t cell, float old);
  void  pidHeader(U8G2 &d);
  // Home: push up from the ring = the motor bar (M1 M2 M3 Bus) in the header,
  // a card about that motor below; down = back to the ring.
  bool     _homeBar = false;
  uint8_t  _barSel = 0;
  uint32_t _barBlinkMs = 0;
  Page     _devBack = BUS;        // where the device page goes back to
  bool     _dnLatch = true;       // run screens: down = PID (edge)
  void stepHomeBar(const JoyDirs &d);
  void drawHomeBar(U8G2 &d);
  void homeBarHeader(U8G2 &d);
  // Points' chips along the bottom, left to right
  enum ChipKind : uint8_t { CK_ADD = 10, CK_SET, CK_TUNE, CK_FIX, CK_PID };   // 0..3 = points A..D
  int     ptChips(uint8_t *k) const;   // kinds in order; returns how many
  uint8_t ptChip() const;              // kind under _ptSel
  void    ptSortPoints();              // letters follow the track: A lowest
  int8_t   _udRep = 0;            // up/down auto-repeat (gains sliders)
  uint32_t _udNextMs = 0;
  uint8_t  _gainSlot = 0;         // PID slot the gains page edits (0 velocity, 1 position)
  // Home = 3D icon carousel (TunerGfx.h): modes, then PID, Auto-tune, Setup, CAN bus
  TunerGfx::Carousel _car;
  uint16_t _seen = 0;             // items opened at least once (no "new" dot); saved
  int  curItem() const;           // the item at the carousel's front
  void jumpToItem(int it);
  void openItem(int it);          // what a click on a carousel item does
  // Explainer cards (TunerLearn.cpp): 2-4 tiny cards per tool, the last a video QR
  uint8_t  _lnItem = 0, _lnCard = 0;
  bool     _lnFirst = false;      // first open: the tool itself opens after the cards
  Page     _lnBack = HOME;
  bool     _lnArmed = false;      // ^ released since the cards opened
  bool     _lnHoldOn = false;     // spring card: holding _lnHold
  float    _lnHold = 0;
  float    _lnPushRef = 0, _lnSpdRef = 0;   // free-spin push and speed (bar scales)
  uint32_t _lnT0 = 0;             // this run's start
  bool learnHas(int item) const;
  void openLearn(int item, bool first);
  void closeLearn(bool toTool);
  void stepLearn(const JoyDirs &d);
  void drawLearn(U8G2 &d);
  void learnHeader(U8G2 &d);
  void learnFromPage();           // double click: this page's cards, else its QR
  void learnDrive();              // the cards' run: capped, the stick sets Power / Voltage
  float    _lnCmd = 0;            // stick-set command (Power / Voltage cards)
  void gfxHeader(U8G2 &d, const char *title, const char *right);
  void emptyMsg(char *buf, size_t n) const;
  void stepRun(const JoyDirs &d);
  // Exact number entry (TunerNum.cpp)
  enum NumWhat : uint8_t { NUM_GAIN, NUM_LIMIT, NUM_RATIO, NUM_TARGET, NUM_SHOOT, NUM_STAGE_IN, NUM_STAGE_OUT,
                           NUM_ARM_ANGLE, NUM_CC_ID, NUM_CC_RATIO };
  struct NumEdit {
    NumWhat what = NUM_GAIN; uint8_t idx = 0;
    const char *title = "", *unit = nullptr, *extra = nullptr;
    uint8_t ints = 3, decs = 3, cur = 0; bool sign = false;
    int64_t v = 0, min = 0, max = 0;    // whole units of the last digit
    float was = 0;
    Page back = HOME;
    int8_t rep = 0; uint32_t repMs = 0, repStart = 0;
  };
  NumEdit _num;
  void numOpen(NumWhat what, uint8_t idx, const char *title, float value, float lo, float hi,
               uint8_t ints, uint8_t decs, const char *unit, const char *extra = nullptr);
  void stepNum(const JoyDirs &d);
  void numApply(bool onExtra, float v);
  void numHeader(U8G2 &d);
  void drawNum(U8G2 &d);
  static const uint8_t *uiFont();
  // Points mode (TunerPoints.cpp), saved as "p0".."p2"
  struct PointCfg {
    uint8_t  n = 2, mech = 0, tuned = 0, feel = 0;  // mech: 0 spins, 1 elevator, 2 arm; feel: 0 medium, 1 soft, 2 stiff
    float    pt[6] = {0, 2, 0, 0, 0, 0};          // rotations (mechanism units)
    float    level = 0;                           // arm: position when level
    float    kG = 0, kA = 0;                      // gravity volts (arm: at level), V/(rot/s^2)
    float    cruise = 5, accel = 20, jerk = 400;  // Motion Magic profile
    uint32_t seq = 0, when = 0;                   // change order; unix time (0 = unknown)
    // v2 (12-09): where zero is. ref 0 none (rotor counts from power-up),
    // 1 hard stop (homed by the user each power-up: position := home),
    // 2 remote CANcoder (absolute). Arm positions: 0 = level when ref 1.
    uint8_t  ref = 0, ccId = 0, pad2[2] = {0, 0};
    float    home = 0;                            // position assigned at the stop
    float    ccRatio = 1;                         // CANcoder rotations per mechanism rotation
  };
  PointCfg _pts[MOTOR_COUNT];
  // Limits for Go to a spot (TunerLimits.cpp), per slot: the ends of travel
  // (moves and jogs stay inside; sent as travel limits, never saved in the
  // motor) and the speed, % of the tuned profile. Volts and amps are the
  // motor's own peak-volt and stator-current settings.
  struct LimCfg { float lo = 0, hi = 0; uint8_t ends = 0, speed = 100, pad[2] = {0, 0}; };
  LimCfg   _lim[MOTOR_COUNT];
  bool     _ptLim = false;
  uint8_t  _ptLimRow = 0, _ptLimCol = 0;
  int8_t   _ptEndTeach = -1;      // teaching the ends: 0 first, 1 second
  float    _endA = 0;
  uint32_t _endOffMs = 0;         // "Click: ends off" asked at             // the first end, while teaching the second
  uint32_t _sfMs[3] = {0, 0, 0};  // safety checks: when each condition started (fight, wrong way, -)
  bool     _hotLock = false;      // too hot: nothing runs until it cools
  void  openPtLim(uint8_t row);
  void  stepPtLim(const JoyDirs &d);
  void  drawPtLim(U8G2 &d);
  void  ptLimHeader(U8G2 &d);
  float ptSpeedK() const { return _lim[_slot].speed >= 10 && _lim[_slot].speed <= 100 ? _lim[_slot].speed / 100.0f : 1.0f; }
  bool  ptInEnds(float p, float margin = -1) const;   // -1: default slack
  int   writeStator(float amps);  // >= 200 or <= 0: off
  bool  safetyHot();              // true = too hot (stopped)
  const char *ptSafety(float pos);   // fight / wrong way during a move, else nullptr
  uint32_t _exportSeq = 0;
  uint8_t  _ptSel = 0;
  bool     _ptMM = true;          // this move uses Motion Magic (else our profile + Position)
  bool     _ptTeach = false, _ptWiz = false, _ptArmed = false, _ptAutoReturn = false;
  int8_t   _ptJog = 0, _ptCfgDev = -1;
  uint32_t _ptJogMs = 0, _ptDelMs = 0, _qMs = 0;
  float    _ptGoal = 0, _qSet = 0, _qVel = 0;
  // Tune wizard phases (order on screen; REF only for elevator / arm, LEVEL only for arm).
  enum WizPhase : uint8_t { W_MECH = 0, W_REF, W_LEVEL, W_ENDS, W_POINTS, W_MODEL, W_PROFILE, W_REFINE, W_RESULT, W_COUNT };
  void  ptWizStart();                     // the Tune wizard from its first step
  bool  ptEndsJog(const JoyDirs &d);      // teach the ends (jog, click, jog, click): true when set
  void  drawEndsJog(U8G2 &d);
  void  ptJogStick(const JoyDirs &d);     // </> held = jog (_ptJog), else stop
  uint32_t _mvScoredT0 = 0;               // _ptT0 of the last scored move
  float    _pwRk = 0, _pwRd = 0;          // gains Refine started from (put back if moves won't settle)
  uint8_t  _pwNoSet = 0;                  // moves in a row that never settled
  uint8_t  _pwPhase = 0, _pwCol = 0;
  bool     _pwWarn = false, _pwMoving = false;
  float    _pwKp0 = 0, _pwKd0 = 0, _pwFrom = 0, _pwT = 0, _pwOver = 0, _pwLastOs = 0, _pwLastLag = 0;
  int      _pwMoves = 0, _pwGood = 0, _pwCross = 0, _pwLastCross = 0;
  int8_t   _pwDir = 1, _pwSign = 0;
  uint32_t _pwRestMs = 0, _pwT0 = 0, _pwArrMs = 0;
  char     _pwLast[24] = {0};
  // Safety (12-09): soft limits on the motor, a move watchdog, gentle first
  // moves (speed scale + stator current limit), homing.
  bool     _homed[MOTOR_COUNT] = {false, false, false};
  bool     _travelOn[MOTOR_COUNT] = {false, false, false};   // per-command travel window on (Points)
  int8_t   _softDev[MOTOR_COUNT] = {-1, -1, -1};   // device with saved soft limits to clear (older firmware left them on)
  bool     _ptFault = false;
  uint32_t _ptBadMs = 0, _ptT0 = 0;
  uint32_t _ptGoMs = 0;           // when the motor first moved this move (0 not yet)
  bool     _ptOnSpot = false;      // end of move settled: no more end push this move
  int8_t   _ptPushDir = 0;         // direction of the one end nudge (0 not started)
  uint32_t _ptTapMs = 0, _ptStillMs = 0;   // nudge start; last time it was moving
  uint32_t _ptRampMs = 0;          // when the current push started (it grows while stuck)
  float    _ptPush = 0, _ptBreak = 0, _ptPushPos = 0;   // push now; push that moved it; where this push started
  float    _ptStall = 0;           // how far short it stalled before the end push (0 none)
  float    _ptScale = 1.0f, _ptFrom = 0;
  uint8_t  _pwStage = 2, _pwSub = 0;
  float    _pwStatorOrig = -1;            // stator limit before the wizard (-1 = not changed)
  bool     _pwStatorEnOrig = true;
  float    _pwCurA = 0;
  // Electrical status: frame rate check and new-fault messages (current slot).
  uint32_t _elecLastMs = 0, _rateTryMs = 0, _lastFaults = 0;
  int8_t   _elecDev = -1;
  void elecCheck();
  float statorNow() const;          // |stator A| of this slot's motor, -1 = unknown
  void ptSoftLimits(bool on);
  void ptRange(float &lo, float &hi) const;
  float ptHoldBand() const;
  float ptCruise() const;   // profile cruise, capped at what the volt limit can reach
  float ptAccel() const;    // profile accel, capped at what the volt limit can do
  float _ptCruiseW = -1, _ptAccelW = -1;   // cruise / accel last written to the motor
  // Move score, try log and suggestion (TunerAdvise.cpp)
  enum { MV_ON, MV_SHORT, MV_OVER, MV_SWING, MV_SLOW, MV_LAG };   // LAG: coasted past, kP too weak to stop it (kP up)
  enum { SG_NONE, SG_KP, SG_KD, SG_BEST };
  struct Try { float kp, kd, ks, cost; uint8_t n, sym; float dc[2]; uint8_t dn[2], ds[2]; };   // cost/sym: the worse direction
  static constexpr int TRY_MAX = 8;
  Try      _ty[TRY_MAX];
  uint8_t  _tyN = 0; int8_t _tyCur = -1, _tySlot = -1;
  float    _mvOver = 0; uint8_t _mvCross = 0; int8_t _mvSign = 0;
  float    _mvLag = 0;            // most the motor trailed the profile while it ran
  char     _mvLine[22] = {0}; uint32_t _mvLineMs = 0;
  uint8_t  _sgKnob = 0; float _sgKp = 0, _sgKd = 0, _sgKs = 0;
  char     _sgText[22] = {0}, _sgChip[6] = {0};
  void mvTrack(float pos);
  void mvReset();
  void mvScore(float pos, float settleS);
  void mvSuggest();
  void mvApply();
  void mvForget();
  // Auto: apply each suggestion after the move it came from, switch to the
  // other point, stop once both directions land clean (or after AUTO_MAX
  // changes, keeping the best try). Down on the chip turns it on.
  uint8_t _mvDi = 0;                   // direction of the last scored move (0 down, 1 up)
  bool    _sgAuto = false;
  uint8_t _sgAutoOk = 0, _sgAutoN = 0;
  static constexpr uint8_t AUTO_MAX = 12;
  void  mvAuto(bool on);
  void ptFeelGains(uint8_t feel, float &kp, float &kd) const;   // Soft / Medium / Stiff -> kP, kD
  uint8_t  _mvPt = 0;              // point the last move went to
  // Gear ratio: motor turns per mechanism turn (1 if unknown). Positions and
  // speeds are in mechanism units; thresholds that mean "the motor moved" or
  // "too fast" are written in motor turns and divided by this.
  float rotR() const;
  void  advise(const MotorCfg &c);   // Steady speed / Position: say what to change on a miss
  void  rescaleUnits(float k);   // the position unit changed: new = old * k          // "on the spot" band (rot)
  bool ptWatch(float pos);
  void ptStageApply();
  void ptRestoreStator();
  void ptShift(float delta);
  bool ptNeedsHome() const;
  bool ptCancoderSetup(uint8_t id, float ccRatio);
  static uint32_t exportNow();    // unix seconds if the laptop set the clock, else 0
public:
  // Laptop export (TunerExport.cpp)
  enum Kind : uint8_t { K_SETUP = 0, K_VEL, K_POS, K_MM, K_SHOOT, K_COUNT };
  bool consoleCmd(int argc, char **argv);   // "!export", "!time <unix>"
private:
  struct Stamp { uint32_t hash = 0, seq = 0, boot = 0, ms = 0, unix = 0; };
  struct SetupSnap { int8_t dev = -1, inv = 0, brake = 0, fb = 0; float limitV = 0, ratio = 1;
                     uint8_t fbId = 0, pad[3] = {0, 0, 0}; float s2m = 1, stator = 0; };   // v2 12-09: + fb .. stator
  Stamp     _stamp[MOTOR_COUNT][K_COUNT];
  SetupSnap _snap[MOTOR_COUNT];
  uint32_t  _boot = 0, _stampChkMs = 0;
  bool      _stampLive = false;     // stamps loaded: a change from now on is a real change
  uint32_t stampHash(int m, int k);
  void stampCheck();
  void loadStamps(Preferences &p);
  void saveStamps(Preferences &p);
  void countBoot();
  void setClock(uint32_t unix);
  void exportAll();
  float ptGravity(float pos) const;
  float ptTol() const;
  bool  ptUseMM() const;
  bool  ptWriteMotion();
  void  ptProfile(float goal, float dt);
  bool  ptStartMove(float goal, bool slowBack = false);   // false = refused (message shown)
  // Off the points: far outside them, Go to a spot offers ways back instead
  // of refusing. Rows: here is <point> / go back slowly / at the stop (home).
  uint32_t _ptIdleWrMs = 0;           // last idle write of changed gains/profile
  uint32_t _ptIgnMs = 0;              // last "why up was ignored" message
  bool    _ptOff = false, _ptOffGo = false;
  uint8_t _ptOffRow = 0;
  bool  ptFarOff(float &by) const;
  bool  ptRestarted() const;
  void  stepPtOff(const JoyDirs &d);
  void  drawPtOff(U8G2 &d);
  void  pointsDrive();
  void  openPoints();
  void  stepPoints(const JoyDirs &d);
  void  pointsHeader(U8G2 &d);
  void  drawPoints(U8G2 &d);
  void  ptComputeProfile();
  void  ptResizeProfile(float oldV);       // volts limit changed: speed / accel follow it
  void  ptWizEnter(uint8_t ph);
  void  stepPointsWiz(const JoyDirs &d);
  void  stepRefine(const JoyDirs &d);
  void  drawPointsWiz(U8G2 &d);
  void  autoStartEnds();          // auto-tune between the outer points (TunerAuto.cpp)
  void  autoBackToPoints(bool ok);
  // Motor slots (TunerMotors.cpp): new-motor popup and the Motors page
  uint64_t _nmIgnore = 0;         // skipped this session
  int8_t   _nmDev = -1;
  uint32_t _nmAutoMs = 0;         // auto-assigned: banner shown since (0 = picker)
  uint8_t  _nmSel = 0, _moSel = 0;
  bool     _nmWasOpen = false;
  Page     _nmBack = HOME;
  uint32_t _nmBlinkMs = 0, _nmCheckMs = 0, _moBlinkMs = 0;
  void newMotorCheck();
  void closeNewMotor();
  void stepNewMotor(const JoyDirs &d);
  void drawNewMotor(U8G2 &d);
  void openMotors();
  void stepMotors(const JoyDirs &d);
  void drawMotors(U8G2 &d);
  void motorsHeader(U8G2 &d);
  void drawRun(U8G2 &d);
  float    _edit[GAIN_COUNT];     // gains being edited
  uint8_t  _bRow = 0, _bTop = 0;  // CAN bus page selection / first shown
  bool     _wasOpen = false;
  int8_t   _devHome = 0;          // dev: pending jump to the carousel (item + 1)
  bool     _running = false;
  uint32_t _brakeUntilMs = 0;     // after a stop: brake this long (position pages)
  bool     _runArmed = false;     // up must be released before Run
  bool     _lastUD = false;       // up/down edge latch
  bool     _lastLR = false;       // left/right edge latch
  int8_t   _gainsDev[MOTOR_COUNT][2] = {{-1, -1}, {-1, -1}, {-1, -1}};   // device last written
  bool     _dirty = false;        // settings changed since last save
  uint32_t _dirtyMs = 0;          // when they last changed (saved 3 s later)
  void markDirty() { _dirty = true; _dirtyMs = millis(); }

  // left/right auto-repeat
  int8_t   _repDir = 0;
  uint32_t _repStartMs = 0, _repNextMs = 0;

  char     _msg[22] = {0};
  uint32_t _msgUntilMs = 0;

  void load();
  void save();
  void message(const char *m, uint32_t ms = 1500);
  int  repeatStep();              // -1 / 0 / +1 this step (with auto-repeat)
  int  lrEdge(const JoyDirs &d);  // -1 / 0 / +1 once per push
  bool udMove(const JoyDirs &d, uint8_t &row, uint8_t n);
  void adjustTarget(int dir, uint32_t heldMs);
  bool ensureGains();
  bool ensureGainsFor(uint8_t slot, uint8_t pid);
  uint8_t pidSlot() const { return (_cfg[_slot].mode == POSITION || _cfg[_slot].mode == AB) ? 1 : 0; }
  bool closedLoop() const { return _cfg[_slot].mode >= VELOCITY; }
  bool protoMode() const { return _cfg[_slot].mode >= SHOOTER; }
  // Modes (TunerModes.cpp)
  bool runRow(const JoyDirs &d, bool onRunRow);   // push up and hold = run
  bool startRun();                // per-mode checks and setup; false = don't run
  void onStop();
  void modeTick();                // while running: shot stats / profile
  void modeAdjust(int dir);       // left/right on the run row in a mode
  void openModePage();
  void stepShoot(const JoyDirs &d);
  void stepAB(const JoyDirs &d);
  void drawShoot(U8G2 &d);
  void drawAB(U8G2 &d);
  bool modeHeader(U8G2 &d);       // header in a mode (false = not in one)
  float abTol() const;
  void stepHome(const JoyDirs &d);
  void stepGains(const JoyDirs &d);
  void stepBus(const JoyDirs &d);
  void stepDevice(const JoyDirs &d);
  void stepSetup(const JoyDirs &d);
  void stepGuide(const JoyDirs &d);
  void openDevice(int dev);
  void openGuide();
  void guideEnter(uint8_t step);
  bool loadSetup(bool force = false);   // read the motor's settings (and enforce the limit)
  int  writeLimit(float volts);
  int  writeCfgF(uint16_t id, float v);
  int  writeCfgI(uint16_t id, int32_t v);
  // QR (TunerQr.cpp) and click handling
  Page     _qrBack = HOME;
  char     _qrL1[16] = {0}, _qrL2[16] = {0};
  bool     _click = false;        // a single click, once no second one followed
  uint32_t _clickPendMs = 0;
  bool clicked() const { return _click; }
  // Robot CAN check (TunerRobot.cpp)
  bool     _robotOn = false;
  Can::HbMode _rPrevHb = Can::HbMode::Auto;
  uint8_t  _rRow = 0, _rTop = 0;
  bool     _rDetail = false;
  void openRobot();
  void closeRobot();
  void stepRobot(const JoyDirs &d);
  void drawRobot(U8G2 &d);
  void robotHeader(U8G2 &d);
  // Shot profiles (TunerShot.cpp): mode "Shot", one profile for all motors.
  struct ShotCfg {
    uint8_t tmpl = 0, roles = 0;       // template; role order (roller, pivot, feeder)
    float   angleDeg = 30, rps = 40, releaseDeg = 10, feedDuty = 0.5f, feedS = 0.5f;
  };
  ShotCfg  _shot;
  uint8_t  _spRow = 0, _spState = 0, _spCoach = 0, _spK = 0;
  bool     _spArmed = false, _spTriedOpp = false;
  int8_t   _spLastK = -1, _spTryK = -1;
  float    _spLastDelta = 0, _spTryDelta = 0;
  uint16_t _spShots = 0, _spHits = 0, _spStreak = 0;
  float    _spSet = 0, _spVel = 0, _spActA = 0, _spActV = 0, _spMin = 0;
  uint32_t _spMs = 0, _spT0 = 0, _spBandMs = 0, _spPhaseMs = 0;
  char     _spTry[32] = {0};
  float &shotKnob(uint8_t k);
  void shotFmt(char *b, size_t n, uint8_t k, float v) const;
  void shotRoles(int8_t &roller, int8_t &pivot, int8_t &feeder) const;
  void shotCoach(bool hit);
  void openShot();
  void stepShot(const JoyDirs &d);
  void shotDrive();
  void shotHeader(U8G2 &d);
  void drawShot(U8G2 &d);
  void openQr();
  bool qrPrepare(const char *slug);          // encode team5026.com/go/<slug>
  void drawQrCode(U8G2 &d, int x0);          // the prepared code, in the blue band
  void stepQr();
  void drawQr(U8G2 &d);
  void openAuto();
  void autoEnter(uint8_t phase);
  void stepAuto(const JoyDirs &d);
  void drawAuto(U8G2 &d);
  void autoHeader(U8G2 &d);
  void autoSamples(float volts);  // fold new status samples into the fit
  void autoFit();
  bool autoWriteGains();
  int  busList(int8_t *ids, int max) const;   // devices to show on the CAN bus page
  void drive();
  void drawHeader(U8G2 &d);
  void drawHome(U8G2 &d);
  void drawGains(U8G2 &d);
  void drawBus(U8G2 &d);
  void drawDevice(U8G2 &d);
  void drawSetup(U8G2 &d);
  void drawGuide(U8G2 &d);
  void guideHeader(U8G2 &d);
  void formatTarget(char *buf, size_t n) const;
};

#endif
