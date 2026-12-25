# Bench: sensor calibration (M7)

Accelerometer, level trim and compass on the NUCLEO-F767ZI, over USB. Do
`bench-params.md` steps 1 to 3 first, because the results are stored as
parameters. **Props off, ESC unplugged.** No radio needed.

Before you start:
- `board.imu_rot` and `board.mag_rot` must be right for how the modules are
  mounted (tilt check, `bench-flight-core.md` section 3).
- `est.mag_ref_n` should be the field where you are (NED, gauss; the World
  Magnetic Model gives it). The compass is scaled to its strength.
- Let the board lie still for a second after every restart (gyro bias).

`cal` below stands for `cargo run --release -- cal` in `tools/fc-link`. Close
other programs that use the port. Nothing on the board changes until a step
has succeeded, so Ctrl-C is safe, and `--dry-run` shows the result only.
Afterwards the board restarts with the new values.

## 1. Accelerometer
`cal accel`, then rest the enclosure on each of its six sides for about 8 s, in
any order, with your hands off and slack in the USB cable: a side counts after
2 s of complete stillness. The tool names the sides still to do. Ten degrees
off is fine; holding it in the hand isn't.

Pass: bias within ±0.5 m/s² per axis, scale within 0.98 to 1.02.

## 2. Level
Stand the airframe (now: the enclosure) on a surface you checked with a spirit
level. `cal level`.

Pass: a few degrees. The enclosure read about roll −3.2°, pitch −2.3° in the
M5 tilt check. Repeat this step once the board is in the airframe.

## 3. Compass
At least a metre from steel furniture, magnets, speakers and laptops, better
outdoors. `cal mag`, then turn the enclosure slowly: a full circle level, on
its nose, on its tail, on each side and upside down. The GPS module has to
turn with it. It stops by itself.

Pass: residual below 3 %. Write down the hard iron. The M5 check saw about
0.5 G, as strong as Earth's field. That can be corrected, but look for its
source first: screws, magnets, a buzzer or speaker near the GPS module. If it
can't be removed, move the module away from it.

## 4. Check
`cal check`, one line a second:

| Do | Pass |
|---|---|
| Level and still | roll and pitch within ±0.5°, `\|a\|` within ±0.5 % |
| Each of the six sides | `\|a\|` within ±0.5 % |
| Turn a full circle level | field within ±10 %, dip within ±5°, `compass ok` throughout |
| Point it north, east, south, west (phone compass, away from the board) | magnetic heading 0, 90, 180, 270 within ±10° |

Unplug and replug the USB cable and check once more: the values are still
there.

## Results
| Step | Date | Result |
|---|---|---|
| 1 | 2026-12-25 | Pass. Bias [-0.059, -0.021, -0.169] m/s², scale [0.9987, 1.0007, 1.0019]. `\|a\|` error at rest 0.03 %, was 2 % |
| 2 | | Not done: waits for the airframe. The enclosure reads within 1° of level |
| 3 | 2026-12-25 | Pass. Residual 0.6 %, 21 of 24 directions, hard iron 0.306 G. `est.mag_ref_n` set to the local field first; its default is Seattle's |
| 4 | 2026-12-25 | Partly. Four headings within 5° of magnetic. Level circle failed: field +24 to +35 % and compass ignored, from the moment the enclosure was set down; +2 to +4 % while carried just before. Probably metal in that surface, not confirmed. Not repeated on the dev board. USB unplug: pass, all five values kept. Six sides not checked |

Repeat all four steps in the airframe.
