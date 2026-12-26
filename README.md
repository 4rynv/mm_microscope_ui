# Micro-manipulator demo

Version of 26 Dec 2026. **Use only this folder.** Do not mix it with the GitHub repo: that one is older and set for 9 V.

## Before anything
- This is for **our machine**: ESP32-S3, 6.5 V supply, already calibrated, rods on. Not for another machine.
- You need a Mac with Python 3.12 or newer (`brew install python@3.12`).
- Plug in the **power adapter first, USB last**.
- All balls in their seats, nothing touching the stage, no cable near the horns.
- At least 10 mm free between the stage and the microscope.

## First time
Open Terminal, type `cd `, drag this folder in, press ENTER. Then, one at a time:

| | Command | What you should see |
|---|---|---|
| 1 | `bash setup.sh` | `Ready.` |
| 2 | `bash flash.sh check` | `OK: the right firmware is loaded.` If not: `bash flash.sh` |
| 3 | `bash stage.sh look` | three times `encoder ...: ok`. Moves nothing |

No answer from the ESP32: unplug the USB, plug it in again, repeat step 3.
If step 3 shows a missing encoder: unplug both, adapter in first, USB last, try again.

## Demos
Run one at a time. The stage always goes to the middle first.

| Command | What it does |
|---|---|
| `bash arrows.sh` | A window with the live microscope. Press Start, then hold a key |
| `bash demo.sh` | Type 5 points (-5 to 5 mm), see the simulation, type `go`, press ENTER |
| `bash focus.sh` | Only the microscope picture, to focus. Moves nothing. `q` closes it |

Keys in `arrows.sh`: arrows = x and y, W / S = z + / -, + / - = faster / slower, Esc = motors off.
X = crosshair. C = characterisation mode:
- **Set scale**: click one edge of a 100 µm bond pad, then the opposite edge. Saved in `scale.json`; a 100 µm box then shows on the crosshair.
- While you move, a green line traces where the crosshair has been on the die (the microscope picture tracks the movement).
- The panel compares the distance the picture moved with the encoders (ratio and angle). **Clear trace** starts again, **Save CSV** keeps the numbers.
Tap W and S shortly first and watch the gap to the lens.
The first time, macOS asks for the camera: allow it, then start the script again.

## Stop
- Esc in the window, any key in `demo.sh`, Ctrl-C, or the BOOT button on the ESP32. The motors go off.
- The stage sinks a little when the motors are off. That is normal.

## If it asks about a horn
It says for example "horn 2 is 18 deg left". Look at the horn. Say yes only if it really is there. If not, stop and ask.

## Never
- Never load other firmware, and never run `calibrate`, `servo` or `park` from the repo **with the rods on**: they drive into the end stops.
- Never use another supply voltage.
- If it says "no saved calibration" or "slipped": stop and ask. Do not calibrate.

`firmware-source/` is the source of the loaded firmware, only to read.

The geometry follows MicroManipulatorStepper (see LICENSE-MicroManipulatorStepper.txt).
