# Bench arming and motor test (FW-2 WP4)

**Props off for every step here.** The flight core is still a stub; the only thing that can spin a motor is the bench arming gate (`fsw/crates/fc-core/src/bench.rs`), run by the control task on every IMU sample.

> **Since FW-3 WP8** the firmware runs the gate in front of the real flight core: armed, the motors get the core's command (only while mode logic is armed too) instead of throttle passthrough. Arming, disarming, the props-off ack and the motor test below work as written; the passthrough section describes FW-2. See `docs/bench-flight-core.md`.

## How the gate works

| | |
|---|---|
| Arms | Only on a rising edge of the RC arm switch (`rc.map[4]`, CRSF ch5 on the bench radio: seen below −0.5, then above +0.5), and only if RC is usable, the throttle stick is below 0.05, a props-off acknowledgement has come over the link since boot, and the loop isn't overrunning. A refused edge needs the switch off and on again |
| Disarms | Arm switch leaves its on position; RC invalid, in failsafe, or older than 250 ms; 3 control-loop overruns in a row; an IMU timeout (5 ms); no uplink frame for 500 ms while a motor test runs |
| Armed, no test | **Throttle passthrough**: every motor gets throttle × 0.20 (full stick = 20 %). After arming or a motor test, it starts following the stick only once the stick has been low |
| Armed, motor test | One motor at the test value (≤ 0.15) for the test time (≤ 3 s); the others stopped (DShot 0), so only that motor turns. Needs the throttle stick low to start |

Values are ICD-004 motor commands. The DShot driver adds the idle offset (`prop.idle` 0.05): command 0 sends DShot 148, so **armed motors idle-spin**, and 0.15 sends ~DShot 433, 0.20 ~DShot 528. Disarmed sends DShot 0, and so do the other motors during a motor test.

Everything the gate does shows up in the defmt log (`bench: ...` lines) and on the link as `BenchStatus` (`fc-link` prints it and writes `bench.csv`).

## Setup

1. Props off. ESC powered from a current-limited supply or a LiPo through a smoke stopper.
2. ESC GND tied to the Nucleo GND, ESC1-4 to PE9 / PE11 / PE13 / PE14. Nucleo on USB only.
3. Radio on, receiver bound, arm switch off, throttle low.
4. Flash: `cd fsw/boards/nucleo-f767zi && cargo run --release` (the bench board since M5 closeout; `nucleo-h723zg` for the H723). Expect `rc: link up` and the motors log showing values `[0, 0, 0, 0]`.
5. Reflashing, resetting or halting the board while the ESC is powered leaves AM32 not responding afterwards (every time on the F767 bench, 2026-12-05): power-cycle the ESC after any of them.

## Throttle passthrough

```
cd tools/fc-link && cargo run --release -- --props-off
```
Flip the arm switch on with the throttle low: `bench: Armed` in the log and `bench ARMED passthrough` on the fc-link status line. Motors idle-spin. Raise the throttle: all four speed up together, up to 20 % at full stick. Checks:
- arm switch off → stop at once;
- radio off → stop within 100 ms (`DisarmedRcLost`);
- arm with the throttle up → refused (`ArmRefusedThrottle`);
- start fc-link without `--props-off` (or power-cycle the board without fc-link) → arming refused (`ArmRefusedPropsOff`).

## Motor order and direction

```
cargo run --release -- motor-test            # 1, 2, 3, 4 in turn, 10 % for 3 s each
cargo run --release -- motor-test -m 3 -v 0.12 -s 2
```
fc-link asks you to type `props off`, then waits for you to arm with the switch (throttle low). It then goes one motor at a time and waits for you: it names the next motor and where it should be, and you press Enter to spin it (the others stopped, DShot 0), `r` + Enter to spin the last one again, or `q` + Enter to quit. Disarming mid-sequence ends the test; arm again and it starts over at the first motor. For each one, check against ICD-005:

| Motor | Position | Spin (from above) |
|---|---|---|
| 1 | front right | CCW |
| 2 | rear left | CCW |
| 3 | front left | CW |
| 4 | rear right | CW |

- Wrong motor turns: fix `MOTOR_MAP` in the board's `src/motors.rs` (ICD-005 `esc.motor_map`), not the wiring or the mixer. Current values: F767 `fsw/boards/nucleo-f767zi/src/motors.rs` `[2, 3, 0, 1]` (2026-12-05: out0 PE9/D6 front left, out1 PE11/D5 rear right, out2 PE13/D3 front right, out3 PE14/D38 rear left); H723 `fsw/boards/nucleo-h723zg/src/motors.rs` `[1, 2, 3, 0]` (2026-11-11).
- Wrong direction: reverse it in the AM32 configurator, or swap two of that motor's three wires.

Ctrl-C in fc-link sends `MotorTestStop`: the test ends at once and the gate stays armed at idle (as does `q`). Killing fc-link any other way (closing the terminal, unplugging USB) stops the uplink, so a running test disarms within 500 ms (`DisarmedLinkTimeout`). Halting the debugger resets the board through the watchdog, and the outputs go quiet.
