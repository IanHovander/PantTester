# Flashing the release firmware onto many boards

This folder flashes the **release build** (`DEBUG_MODE 0`) of the PantTester firmware onto boards one after another, while your sketch stays on `DEBUG_MODE 1` for testing.

| | Debug build (`DEBUG_MODE 1`) | Release build (`DEBUG_MODE 0`) |
|---|---|---|
| Serial console | yes | none |
| "MotorTester" WiFi network, web page, OTA uploads | yes | none (radio never turns on) |
| Flash used | ~89% | ~31% |

## What you need

- Windows with PowerShell 5.1 or newer (built into Windows 10 and 11).
- The Arduino IDE 2.x with the **esp32** core and the three libraries listed in the [main README](../README.md#building-and-flashing). The script uses the IDE's own `arduino-cli` and the core's `esptool`, so there's nothing else to install.
- If PowerShell refuses to run the script, use the `.cmd` launcher. It starts PowerShell with `-ExecutionPolicy Bypass` for this script only.

## How it works

- **The snapshot.** The script copies the sketch to a temp folder, sets `DEBUG_MODE 0` in that copy only, compiles it, and keeps the four `.bin` files in `bin\`. Your sketch folder is never edited. Every board gets exactly the same build, and nothing is recompiled per board.
- **The loop.** You plug a board in, it flashes and beeps, you unplug it, and you plug in the next one.
- **Calibration is kept.** Only the bootloader, partition table, boot_app0 and app are written (the same four parts the Arduino IDE writes). The NVS area that holds a board's joystick and 12 V calibration is never touched.
- **Your debug board is protected.** Any board already plugged in when the script starts is listed, and it is skipped unless you press **Y**. It is recognized by its MAC address, so it stays skipped even if you unplug it and plug it back in.
- **Every flash is logged** to `flash-log.csv`: time, board number, MAC, port, ok/FAILED, and the build hash.

## Step by step

### Before you start (once per session)

1. **Close the Arduino IDE Serial Monitor** and anything else that has a board's COM port open. The flasher can't use a port that something else is holding.
2. **Decide whether your current code should go out.** The snapshot is whatever the code was when it was last built (see `bin\build-info.txt`).
   - If the snapshot is still right, do nothing.
   - If you've changed the code since then and want those changes on the boards, rebuild the snapshot (next section).
   - The script also checks this for you. If any sketch file is newer than the snapshot, it lists the files and asks: press **R** to rebuild, or any other key to flash the old snapshot.
3. **Have the boards and one USB-C data cable ready.** Each board is powered from USB while it's flashed, so you don't need 12 V.

### Start the flasher

Double-click **`Flash Release Boards.cmd`** in this folder, or run it from PowerShell in the repo's top folder:

```powershell
.\release-flash\Flash-Release.ps1
```

To rebuild the snapshot from the current sketch first:

```powershell
.\release-flash\Flash-Release.ps1 -Rebuild
```

### Answer the "already plugged in" question

If a board is connected when the script starts (for example the one you're debugging), you'll see:

```
>> Boards already plugged in
   COM11  MAC A8:46:74:F1:42:74  -> flash this one with release firmware? [y/N]
```

- Press **Enter** or **N** to leave it alone. This is the default.
- Press **Y** only if that board should get the release firmware too.

### Flash each board

The window says `>> Plug in board #1   (Q = quit)`. Then, for each board:

1. **Plug the board in.** The script finds it within about half a second. You don't need to choose a COM port.
2. **Don't touch it while it says `Flashing... don't unplug.`** This takes about 5–10 seconds.
3. **Listen for the result:**
   - Two rising beeps and green `BOARD #n DONE`: the board is flashed and verified. It reboots into the release firmware, so the OLED should show the normal UI.
   - One long low beep and red `FLASH FAILED`: see [If a board fails](#if-a-board-fails).
4. **Unplug the board.** The window says `Unplugged.` and moves on to the next board number.
5. Repeat with the next board.

If you plug in a board that was already flashed in this run, the script asks before flashing it again (default **N**).

When you're finished, press **Q** while the window is waiting for a board. It prints the totals (`n board(s) flashed OK, m failed`). The window stays open until you press a key.

### Check a flashed board (optional, spot-check)

- The OLED shows the normal UI after boot.
- On a phone, check the WiFi list: there should be **no "MotorTester" network** near the board. If there is one, that board is still running a debug build.
- A **new board** still needs its factory calibration, just like a debug board. Power it from 12 V while holding the joystick button, then sweep the stick and click.

## If a board fails

1. **Unplug it and plug it back in.** Wait for `Plug in board #n` and let it try again. Most failures are a loose cable or a port that was still busy.
2. **Is something else using the port?** Close the Serial Monitor, the IDE upload, or another flasher window.
3. **Force download mode.** Hold **BOOT** (IO9 pulled to GND) while you plug the board in, then release it. The chip waits in its ROM bootloader, and the flash will work even if the firmware on it is broken.
4. **Still failing?** Set the board aside and note its MAC from the window or `flash-log.csv`. A board that boot-loops with `invalid header: 0xffffffff` has blank flash (nothing ever landed), not a hardware fault, and step 3 usually fixes it.

## Other options

| Command | What it does |
|---|---|
| `Flash-Release.ps1` | Uses the existing snapshot (it builds one if none exists), then flashes boards in a loop |
| `Flash-Release.ps1 -Rebuild` | Rebuilds the snapshot from the current sketch, then flashes |
| `Flash-Release.ps1 -BuildOnly` | Only builds the snapshot, without flashing. Use it to get ready ahead of time |
| `Flash-Release.ps1 -Erase` | **Wipes the whole chip** on each board before flashing. This also **erases calibration** and saved settings, so use it only for a true factory reset |

## Going back to debug on a board

Release boards have no OTA, so a debug build can't be pushed to them over WiFi. To put debug firmware back on a board, plug it in by USB and upload from the Arduino IDE as usual (`DEBUG_MODE 1`). Calibration is kept that way too.

## Files

The script builds from the sketch in [`../5026_3_MotorTester_For_PCB`](../5026_3_MotorTester_For_PCB).


- `Flash-Release.ps1`: the script.
- `Flash Release Boards.cmd`: double-click launcher.
- `bin\`: the snapshot (`bootloader.bin`, `partitions.bin`, `boot_app0.bin`, `app.bin`) plus `build-info.txt` (when it was built, and the app hash).
- `flash-log.csv`: one line per board flashed. Created on first use; git ignores it and `bin/`.
