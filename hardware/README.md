# PantTester PCBs

PantTester is two stacked PCBs inside a 3D-printed grip. These files were exported from EasyEDA Pro on 2026-12-02.

| | What it does | Files |
|---|---|---|
| [**Board 1**](board1) | Main board: ESP32-C3, thumbstick, OLED socket, three PWM outputs on Molex SL connectors, ATO breaker holders and Anderson Powerpole pads (4-layer) | Gerber zip, schematic PDF, EasyEDA Pro project |
| [**Board 2**](board2) | Power board behind Board 1. It adds a second copper path for the battery current to the three Anderson outputs. It has no components. | Gerber zip, EasyEDA Pro project |

## Ordering boards

Upload each Gerber zip to your PCB fab as-is (for example JLCPCB). Both boards are 4-layer.
- **Board 1:** `board1/PantTester_Board1_Gerber.zip`
- **Board 2:** `board2/PantTester_Board2_Gerber.zip`

## Editing

Open the `.epro2` file in [EasyEDA Pro](https://pro.easyeda.com) (free; desktop app or browser) with **File → Open Project**. The parts list (BOM) is in the project: **File → Export → Bill of Materials**.

The projects are also on OSHWLab, still waiting for review at the time of writing: [Board 1](https://oshwlab.com/ianhovander/prototypetester) · [Board 2](https://oshwlab.com/ianhovander/prototypetester_board2).

Everything else (3D model, case print files, parts links): https://www.team5026.com/PantTester

Questions and build notes: [Chief Delphi thread](https://www.chiefdelphi.com/t/panttester-handheld-motor-spinner-for-prototypes/526622)

License: CC BY-NC-SA 4.0, the same as the rest of this repo.
