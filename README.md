# PantTester firmware

Firmware for the **PantTester**, FRC Team 5026's handheld motor tester. Plug in a 12 V battery and up to three PWM motor controllers, then drive them with the thumbstick. The OLED shows the battery voltage and each output's setting.

The board is an ESP32-C3 (ESP32-C3-MINI-1U) with a thumbstick, a 128x64 SSD1306 OLED, Anderson power connectors and three Molex SL PWM outputs.

## Links

- Chief Delphi thread (questions, build notes): https://www.chiefdelphi.com/t/panttester-handheld-motor-spinner-for-prototypes/526622
- 3D model you can take apart: https://www.team5026.com/PantTester
- PCBs (Gerbers, schematic, EasyEDA Pro projects): [`hardware/`](hardware). They're also on OSHWLab once its review finishes: [main board](https://oshwlab.com/ianhovander/prototypetester), [Anderson connector board](https://oshwlab.com/ianhovander/prototypetester_board2)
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

## First-time calibration

Hold the thumbstick button down while you power the board on.

- **New board:** connect 12 V, then sweep the stick around its full range and click. The board saves the stick's range and calibrates the voltage reading to 12 V.
- **Board that's already calibrated:** a menu lets you redo the stick range or the voltage on its own.

The stick's center is captured again at every power-up, so leave it alone while the board starts.

## Web page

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
