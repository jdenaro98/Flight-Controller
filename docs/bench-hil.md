# Bench: hardware in the loop (M6)

The board runs its real scheduler, control task and flight core; the PC plays
the sensors, the receiver and the vehicle (ICD-007 "HIL"). Needs the
NUCLEO-F767ZI and its USB cable. No radio, battery, ESC or motors: leave the
ESC unpowered or its signal wires off.

Close `fc-link` first: only one program can hold the port. Each check prints
`PASS` or `FAIL`. Fill the results table in as you go.

## 0. Without a board
```sh
cd fsw
cargo test -p hil
cargo run --release -p hil -- --port virtual fly
```
Checks the PC side against the same flight core running on the PC. It says
nothing about the target.

## 1. Link round trip
The F767's debugger is an ST-LINK V2-1; ICD-007's numbers are from the H723's V3.
```sh
cd fsw/boards/nucleo-f767zi && cargo run --release --example link_rtt   # leave running
cd tools/fc-link && cargo run --release -- rtt                          # lockstep, 30 s
cargo run --release -- rtt --rate 1000                                  # 1 kHz, 30 s
```
Pass: 0 lost, 0 bad. A lockstep median above 1 ms still works, slower than
real time.

## 2. Flash the HIL firmware
```sh
cd fsw/boards/nucleo-f767zi && cargo run --release --features hil       # leave running
```
Pass: the log warns "HIL build (M6)" and only the red LED blinks, fast.

## 3. Fly the built-in plant
```sh
cd fsw
cargo run --release -p hil -- fly
```
Add `--gps-home` to take home from GPS on arming, as flight firmware does.

45 s of sim time. Pass: board and PC core within 1e-4 on every motor and step,
same modes, 0 bad frames, 0 lost bytes, 0 overruns, worst step ≤ 100 µs.

The tool uploads the parameters of the run first (M7).

## 4. Replay the Simulink vectors
```sh
cargo run --release -p hil -- replay
```
Needs `models/test-vectors/closed_loop/` (written by `harness_closed_loop`
test 9). Pass: `FlightMode` as recorded, motors within 0.01 away from mode
changes (the limit of the PC replay, which measures 0.005).

## 5. Faults
```sh
cargo run --release -p hil -- faults
```
Pass: all five. By hand: halt the core from a debugger during a `fly` run; the
watchdog must reset the board.

## 6. Real time
```sh
cargo run --release -p hil -- fly --rate 1000
```
Record the late steps. No limit: USB CDC becomes a follow-up if they matter.

## 7. Simulink
Rebuild the model once with `build_harness_closed_loop`, then in MATLAB:
```matlab
setenv('FC_HIL_PORT', 'virtual')                 % first: no board
r = fly_closed_loop(closed_loop_params('quad_x_7in', 'fsw_host', 3), closed_loop_mission());
setenv('FC_HIL_PORT', '/dev/cu.usbmodemXXXX')    % then the board
runtests('test_harness_closed_loop', 'ProcedureName', 't08_hil_matches_sil')
```
Needs `cargo build --release -p sil -p hil` in `fsw/`.

## Afterwards
Flash the normal firmware back (`cargo run --release`). Both builds write the
same file, so always rebuild before flashing.

## Results (NUCLEO-F767ZI)
Final run 2026-12-24, on `e3e5990` plus the code moved to the flash's ITCM
interface (`memory.x`). Check 1 is from the same evening, on the first build.

| Check | Result |
|---|---|
| 1 Round trip, lockstep p50 / p99 / max | Pass: 0 lost, 0 bad of 27,275. 1.00 / 1.99 / 10.8 ms, 0.91x real time |
| 1 Round trip, 1 kHz | Pass: 0 lost, 0 bad of 30,000. 1.62 / 2.77 / 25.9 ms, 90.8 % over 1 ms |
| 3 Fly, three runs: motors, worst step, speed | Pass: motor difference 0.000000, 461 of 461 modes, 0 bad, 0 lost, 0 overruns. Worst 93.5 / 93.8 / 95.1 µs, mean 51 µs, ~0.72x |
| 4 Replay: motors, modes | Pass: motors within 0.0050 of the model, 739 of 739 modes, worst 85.0 µs |
| 5 Faults | Pass, all five |
| 5 Debugger halt, armed, 2 s, twice | Pass: the IWDG reset the board both times (RCC_CSR bit 29, IWDG not frozen in debug), `fc-hil` stopped with an error 0.63 s after the halt and nothing re-armed (both seen on the second run). The debugger held the core at reset until resumed, so an unaided restart isn't shown |
| 6 Real time: late steps | 44,999 of 45,000 late: the ST-LINK round trip alone is ~1 ms. Worst step 93.6 µs |
| 7 Simulink t08 | **Open.** The MATLAB license had expired. `harness_closed_loop.slx` still needs the rebuild that adds the HIL variant |

Worst step on the way there (fly / replay, µs):

| Build | Fly | Replay |
|---|---|---|
| First HIL build | 143.2 | 127.5 |
| + FPU square root | 134.5 | not run |
| + less work per step (allocator, GPS latency correction) | 124.4 | 111.6 |
| + code on the ITCM interface, ART and prefetch on | 95.1 | 85.0 |

Statics in DTCM gained nothing measurable, and opt-level 2 and `s` were
slower. The margin in flight is about 5 µs, so measure again after any change
to the 1 kHz step.

The normal build with the same changes, disarmed, 60 s: worst step 59.2 µs,
mean 25.1 µs, CPU 15.0 %, IMU edge to DShot 182.9 µs worst, no bus or link
errors. Armed with real sensors and motors is still to do (ESC and radio), and
so is the halt test with the ESC powered (`timing-fw3.md`): HIL always sends
the motors zero.

Stop `probe-rs` with Ctrl-C. Killing it, or `probe-rs reset`, leaves the core
halted: the board goes silent until `probe-rs` attaches again.
