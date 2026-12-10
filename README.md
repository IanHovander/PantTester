# PantTester firmware

Firmware for the **PantTester**, FRC Team 5026's handheld motor tester. Plug in a 12 V battery and up to three PWM motor controllers, then drive them with the thumbstick. The OLED shows the battery voltage and each output's setting.

The board is an ESP32-C3 (ESP32-C3-MINI-1U) with a thumbstick, a 128x64 SSD1306 OLED, Anderson power connectors and three Molex SL PWM outputs.

## Links

- Chief Delphi thread (questions, build notes): https://www.chiefdelphi.com/t/panttester-handheld-motor-spinner-for-prototypes/526622
- 3D model you can take apart: https://www.team5026.com/PantTester
- PCBs (Gerbers, schematic, EasyEDA Pro projects): [`hardware/`](hardware). They're also on OSHWLab: [main board](https://oshwlab.com/ianhovander/prototypetester), [Anderson connector board](https://oshwlab.com/ianhovander/prototypetester_board2)
- Case print files (Bambu Studio, PETG, 0.4 mm nozzle): [front](https://www.team5026.com/go/pt-case-front), [back](https://www.team5026.com/go/pt-case-back)
- Related: [PantBlocks](https://www.chiefdelphi.com/t/pantblocks-yet-another-prototyping-system/505571), 5026's prototyping system

## Building and flashing

The sketch is in [`5026_3_MotorTester_For_PCB/`](5026_3_MotorTester_For_PCB). Open `5026_3_MotorTester_For_PCB.ino` in the Arduino IDE.

1. **Board support:** install the **esp32** core by Espressif (tested with 3.3.11).
2. **Board:** pick *ESP32C3 Dev Module*, and set **USB CDC On Boot: Enabled**. The M1 and M2 outputs use the UART0 pins, so the serial monitor has to run over USB.
3. **Libraries** (Library Manager):
   - U8g2 by olikraus (tested 2.35.30)
   - ezButton (tested 1.0.6)
   - WiFiManager by tzapu (tested 2.0.17)
4. Plug the board in over USB-C and click **Upload**.

With arduino-cli:

```
arduino-cli compile --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc 5026_3_MotorTester_For_PCB
arduino-cli upload  --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc -p <port> 5026_3_MotorTester_For_PCB
```

If a new board's OLED stays blank and the serial log repeats `invalid header: 0xffffffff`, the flash is empty: upload the firmware.

### Debug and release builds

`DEBUG_MODE` in [`DebugConfig.h`](5026_3_MotorTester_For_PCB/DebugConfig.h) picks the build:

- `1` (debug, the default in the repo): serial log over USB, plus the Wi-Fi web page and over-the-air updates described below.
- `0` (release): no serial output, and the radio never turns on. The Wi-Fi, web page and OTA code isn't even compiled in, so the release build is less than half the size (about 31% of flash instead of 89%).

### Flashing many boards with the release build

[`release-flash/`](release-flash) holds a Windows script that builds the release firmware once, without editing your sketch, then flashes it onto boards one after another. You plug a board in, it flashes and beeps, and you unplug it. It keeps each board's calibration. Step-by-step instructions are in [`release-flash/README.md`](release-flash/README.md).

### OLED hot-swap

The OLED can be unplugged and plugged back in while the board is running. The firmware notices within about a tenth of a second and sets the screen up again.

## CAN firmware: a handheld tuner for Krakens (work in progress)

[`5026_3_MotorTester_CAN/`](5026_3_MotorTester_CAN) is a second sketch for a CAN version of the board. It drives Kraken / Talon FX motors over CAN with no roboRIO or laptop, and works like a small Phoenix Tuner:

- Duty, voltage, velocity and position control, plus shooter and shot-profile modes
- Gains editing, with exact number entry for gains and gear ratios (entered as tooth stages)
- Auto-tune of kS/kV/kA/kG, and a Motion Magic tune wizard with safe bring-up: a travel window sent with every command (nothing saved in the motor), a following-error watchdog, and gentle low-current first moves
- Arm gravity compensation, zeroed from a hard stop or a remote CANcoder
- Live motor current, supply voltage, temperature and faults (2026 firmware); the Motion Magic watchdog stops on a brownout or when stuck at the current limit
- Shooter mode with an optional Motion Magic Velocity spin-up ramp
- Device tools: blink, change CAN ID, factory reset, and a robot CAN-bus check
- An export to robot code: open [`tools/PantTester-export.html`](tools/PantTester-export.html) in Chrome or Edge, plug the PantTester in over USB, and it writes a Phoenix 6 `TalonFXConfiguration` Java file

It speaks the 2025 and 2026 Talon FX firmware protocols directly. Phoenix isn't involved, and the motor firmware doesn't need updating. Motion Magic has only been tested on 2026 firmware so far.

Hardware: IO21 = CAN TX and IO20 = CAN RX into an SN65HVD230 transceiver, in place of the M1/M2 PWM outputs. Build it the same way as the PWM sketch (same core, board settings and libraries). It doesn't use Wi-Fi.

Known board issue: the ESP32-C3 prints its boot log on IO21, which knocks Talons off the bus at power-up. The firmware wakes them up again, and the next board revision moves CAN TX to another pin.

## First-time calibration

Hold the thumbstick button down while you power the board on.

- **New board:** connect 12 V, then sweep the stick around its full range and click. The board saves the stick's range and calibrates the voltage reading to 12 V.
- **Board that's already calibrated:** a menu lets you redo the stick range or the voltage on its own.

The stick's center is captured again at every power-up, so leave it alone while the board starts.

## Web page (debug build only)

The board broadcasts an open Wi-Fi network called **MotorTester**. Join it and open http://192.168.4.1 to see live diagnostics: stick, battery, outputs and system info.

Once the firmware has been flashed over USB, later builds can be uploaded over Wi-Fi: pick the board's network port in the Arduino IDE. The over-the-air update password is `OTA_PASSWORD` in `WebMonitor.cpp`. It ships as `change-me`: **set your own before you flash.** Anyone on the network who knows it can reflash the board.

## Pins (5026_3 board)

| Function | GPIO |
|---|---|
| Stick X / Y / button | 0 / 1 / 6 |
| Battery sense | 3 |
| OLED SCL / SDA | 4 / 5 |
| M1 / M2 / M3 PWM | 21 / 20 / 7 |

On this board revision, the M1 and M2 pads are swapped in the PCB routing. The firmware swaps the pins back, so "M1" on the screen drives the M1 connector.

## License

[CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/), the same license as the boards. You may copy, change and share it, with credit, under the same license. To sell it, ask first.
