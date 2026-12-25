# Bench: stored parameters (M7)

Checks what the host tests can't: the real flash, the watchdog during a save,
and the timing of the control loop. Needs the NUCLEO-F767ZI on USB. **ESC
unpowered or unplugged, props off.** No radio needed except for step 6.

`param` below stands for `cargo run --release -- param` in `tools/fc-link`.
Only one program can hold the port, so close other `fc-link`s and `fc-hil`.
Stop probe-rs with Ctrl-C only. It halts the board at every reset unless it
runs with `--no-catch-reset`, so use that flag when a step restarts the board.

## 1. First boot
```sh
cd fsw/boards/nucleo-f767zi && cargo run --release     # leave running
param status
param list
```
Pass: the log says `params: nothing stored, defaults`; `status` says the same;
`list` shows `rc.map`, `esc.motor_map` and `board.*` as in `fc-firmware`'s
`radio.toml` and the board's `board.rs`. If the log says `dual-bank mode` instead, stop:
the option bytes aren't the factory ones.

## 2. Change, save, power cycle
```sh
param set ml.rtl_alt 21 --save
param list --changed
```
Unplug the USB cable, plug it in again, `param list --changed`.
Pass: `* ml.rtl_alt 21` before and after, `param status` says `stored: ok`,
and the board didn't restart during the save (a watchdog reset would end the
`cargo run` session or start its log over).
`param reboot` checks the same without the cable, except for a real power-up.

## 3. Reflash
Run the firmware again (`cargo run --release`), then `param list --changed`.
Pass: `ml.rtl_alt` is still 21.

## 4. Refusals
```sh
param set rate.kp 9 9 9
param set batt.v_crit 4
```
Pass: both refused with the parameter's name, `param list --changed` unchanged.

## 5. Loop timing during a listing and a save
With the firmware's log open, repeat `param list` ten times, then
`param save` ten times.
Pass: `loop run` shows 0 missed samples and 0 overruns after the listings.
During the saves a few overruns or a missed sample are acceptable (the CPU
waits for the flash, disarmed); write them down. The worst armed step
(99 µs of 100 allowed on this board before M7) has to be measured again as in
`bench-flight-core.md` section 2, once the ESC is back.

## 6. Arming (radio needed)
Arm on the bench as in `bench-arming.md`, then `param set ml.rtl_alt 22`.
Pass: refused with "not while armed". Disarm, `param set` works again, and the
arm switch has to go off and on before the gate arms.

## 7. Clean up
`param defaults --save`, `param list --changed` shows nothing. This also
removes a sensor calibration; do it before `bench-calibration.md`, or `param
export` first.

## Results
The M7 patches on `293e6a6` with M6 patches 1 to 4, disarmed, no ESC or radio.

| Step | Date | Result |
|---|---|---|
| 1 | 2026-12-24 | Pass. Nothing stored, read in 27 ms |
| 2 | 2026-12-24 | Pass with `param reboot`. USB cable unplugged 2026-12-25: pass, starts without a debugger, values kept |
| 3 | 2026-12-24 | Pass |
| 4 | 2026-12-24 | Pass, both refused by name |
| 5 | 2026-12-24 | Pass: 0 missed, 0 overruns after 10 listings and 10 saves of one changed value. Worst step 80.8 µs, from the start-up seconds; at most 75.6 µs during the listings, 74.4 µs during the saves. A save of a full calibration (larger) and the armed step not measured |
| 6 | | Needs the radio |
| 7 | 2026-12-24 | Pass |

All of M7 on the merged M6 (`9844044`), 2026-12-25:

| Check | Result |
|---|---|
| Step 5 again, disarmed | Pass: 0 missed, 0 overruns. Largest worst step in a second 38.8 µs idle, 37.5 µs listing, 37.4 µs saving |
| Save of a full calibration (`cal.*`), restart, five more saves | Pass: values back exactly, 37.4 µs worst |
| `fc-hil fly`, three runs (limit 100 µs) | Pass: worst step 96.1, 95.7, 94.3 µs. Motors and modes as on the PC, 0 overruns. No parameter differed from the simulator's, so none was uploaded |
| `fc-hil faults` | Pass, all five |

The flight margin is about 4 µs: measure again after any change to the step.
