#ifndef CAN_CONSOLE_H
#define CAN_CONSOLE_H

// ============================================================================
// USB-serial CAN console: the Lawicel / slcan ASCII protocol, so the PantTester
// works as a USB-CAN adapter for PC tools (our can-bringup scripts, python-can
// "slcan", SavvyCAN, or Linux slcand -> SocketCAN for Phoenix 6), plus a few
// PantTester-only commands that start with '!'.
//
// Standard slcan (each command ends with CR):
//   S0..S8   bitrate 10k..1M (S4=125k S5=250k S6=500k S7=800k S8=1M; 1M default)
//   O        open: stream frames, normal mode (sends + ACKs)
//   L        open listen-only: stream frames, never touch the bus (sniffing a robot)
//   C        close: stop streaming, back to normal mode (UI keeps working)
//   tIIILDD..        send standard frame      TIIIIIIIILDD..  send extended frame
//   rIIIL / RIIIIIIIIL  remote frames
//   V / N / F / Z0 Z1   version / serial / status flags / timestamps off/on
// Received frames stream as the same t/T/r/R lines (+4 hex ms if Z1).
//
// PantTester extensions (reply lines start with '#'):
//   !info            engine status, heartbeat, Talon FX IDs heard
//   !hb off|auto|host|dis   heartbeat mode (see CanBus.h HbMode)
//   !hbv 0|1         heartbeat payload byte order variant
//   !en 1|0          Host mode: request robot ENABLED / disabled
//   !k               keepalive (any command counts; 500 ms deadman)
//   !per N MS FRAME  periodic slot N (0..7) sends FRAME (slcan t/T text) every MS
//   !per N 0         clear slot N        !clr  clear all slots
//   !q 1|0           pause / resume frame streaming (console stays open)
// ============================================================================

#include <Arduino.h>

namespace CanConsole {
void begin();   // after Serial.begin() and Can::begin()
void step();    // call every loop(): parses PC commands
bool isOpen();  // streaming to a PC right now

// Dev/test hooks set by the sketch:
//   !joy X Y BTN MS   fake the stick (X, Y -1..1, Y -1 = up; BTN 0/1) for MS ms
//   !fb               dump the next OLED frame ("#fb <page> <hex>" lines)
void setJoyHook(void (*fn)(float x, float y, bool btn, uint32_t ms));
void setFrameDumpHook(void (*fn)());
//   !ui OPEN [M]      dev/test: open (1) or close (0) the Tuner, on motor M 1..3
//   !ui 2 M ITEM      dev/test: Tuner open on motor M, home carousel at ITEM
//                     (0-6 modes, 7 PID, 8 Auto-tune, 9 Setup, 10 CAN bus)
//   !pin S ID         pin motor slot S (1..3) to CAN ID (-1 = auto)
void setUiHook(void (*fn)(int open, int motor, int font));
// Other "!name args" commands (e.g. the Tuner's export): return true if handled.
void setTextHook(bool (*fn)(int argc, char **argv));
}

#endif
