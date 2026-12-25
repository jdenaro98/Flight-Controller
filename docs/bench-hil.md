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
45 s of sim time. Pass: board and PC core within 1e-4 on every motor and step,
same modes, 0 bad frames, 0 lost bytes, 0 overruns, worst step ≤ 100 µs.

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
Firmware: the M6 patches on `4cb595f` plus the rotation fix `293e6a6`.
Worst steps in brackets are with the hardware square root in
`fc-core/src/math.rs`.

| Check | Date | Result |
|---|---|---|
| 1 Round trip, lockstep p50 / p99 / max | 2026-12-24 | Pass: 0 lost, 0 bad of 27,275. 1.00 / 1.99 / 10.8 ms, 0.91x real time |
| 1 Round trip, 1 kHz | 2026-12-24 | Pass: 0 lost, 0 bad of 30,000. 1.62 / 2.77 / 25.9 ms, 90.8 % over 1 ms |
| 3 Fly: motors, worst step, speed | 2026-12-24 | **Fail on step time**: worst 143.2 µs (134.5). Motor difference 0.000000, 461 of 461 modes, 0 bad, 0 lost, 0 overruns, 0.68x |
| 4 Replay: motors, modes | 2026-12-24 | **Fail on step time**: worst 127.5 µs. Motors within 0.0050 of the model, 739 of 739 modes, 0.65x |
| 5 Faults | 2026-12-24 | Pass, all five. The debugger halt by hand is not done |
| 6 Real time: late steps | 2026-12-24 | 44,999 of 45,000 late (0.68x); the ST-LINK round trip alone is ~1 ms. Worst step 147.8 µs |
| 7 Simulink t08 | | Not run |

**Open: the in-flight step is over 100 µs.** It never reached the 200 µs
overrun budget. Worst one-second stage maxima while armed: est 56, ml 29,
pos 28, att 13, rate 10, alloc 29 µs (the replay's estimator peaks higher,
~90 µs). The hardware square root saves about 9 µs. Statics in DTCM gained
nothing measurable; opt-level 2 and `s` were slower.
