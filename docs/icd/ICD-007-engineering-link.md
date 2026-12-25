# ICD-007 Engineering Link

Status: draft v0.1 (2026-11-02). Major version 0 (`fc_msgs::ICD_007_MAJOR`).
Producer: firmware `link` task (`fsw/boards/nucleo-h723zg/src/main.rs`); uplink: `tools/fc-link`
Consumer: `tools/fc-link` (PC recorder, parameters), the HIL side `fsw/hil` (M6); uplink: firmware `uplink` task (`uplink.rs`)
Code: `fsw/crates/fc-frame` (framing), `fsw/crates/fc-msgs` (messages)

The board-to-PC data stream for bench work: sensor logs for Simulink and timing checks. It is **not** the ground-station protocol; that will be MAVLink. defmt over RTT stays the debug log.

## Physical layer
| Item | Value |
|---|---|
| Port | USART3 TX (PD8) → ST-LINK V3 virtual COM port, the same USB cable as flashing. Uplink: ST-LINK VCP → USART3 RX (PD9), DMA1 S7 ring buffer (FW-2 WP4) |
| Format | 2 000 000 baud, 8N1, no flow control (`board::LINK_BAUD`; 921600 until FW-2 WP5). USART3's 130 MHz kernel clock divides to it exactly. `fc-link --baud` must match |
| Direction | Board → PC for data. PC → board for bench commands (FW-2 WP4, below) and, in `hil` builds, the sim's sensor frames (M6, "HIL" below) |

## Frame
```
COBS( msg_id u8 | icd_major u8 | payload | crc16 u16 LE ) 0x00
```
| Field | Notes |
|---|---|
| `msg_id` | `fc_msgs::id`. Ranges: 0x01-0x1F sensors (ICD-001), 0x20-0x2F state/control (ICD-002/003), 0x30-0x3F actuators (ICD-004), 0x40-0x4F power/ESC, 0x50-0x5F navigation, 0x60-0x6F system, 0xF0-0xFF link control. 0x00 is never used |
| `icd_major` | Major version of the ICD that defines the message. A receiver drops a frame whose version it doesn't know instead of misreading it |
| `payload` | The message encoded with [postcard](https://postcard.jamesmunns.com/wire-format) v1: fields in ICD order, integers as varints (`u16`/`u32`/`u64`), `f32`/`f64` as little-endian IEEE 754, `bool` as one byte, arrays without a length prefix |
| `crc16` | CRC-16/IBM-3740 (CCITT-FALSE): poly 0x1021, init 0xFFFF, no reflection, no final XOR. Check value for `"123456789"` is 0x29B1. Covers `msg_id`, `icd_major` and `payload` |
| COBS | Consistent Overhead Byte Stuffing over the whole raw frame, so the only `0x00` on the wire is the delimiter after each frame. A receiver that joins mid-stream or loses a byte resynchronises at the next `0x00` |

## Link budget (FW-2 WP5)
Worst-case frame sizes on the wire (delimiter included), from `fc_frame::frame_len`, at the rates in "What the firmware sends". 2 Mbaud 8N1 carries 200 kB/s. `fc-frame`'s `full_stream_fits_the_link` test fails if the worst case passes 65 %.

| Message | Bytes | Rate | kB/s | % of 2 Mbaud |
|---|---|---|---|---|
| `ImuSample` | 61 (typically 53) | 1 kHz | 61.0 | 30.5 |
| `ActuatorCommand` | 50 (typically 44) | 1 kHz | 50.0 | 25.0 |
| `RcInput` | 83 (largest frame, `fc_frame::MAX_WIRE_LEN`) | 50 Hz | 4.2 | 2.1 |
| `MagSample` | 30 | 100 Hz | 3.0 | 1.5 |
| `BaroSample` | 25 | 50 Hz | 1.3 | 0.6 |
| `GpsFix` | 63 | 10 Hz | 0.6 | 0.3 |
| `BenchStatus` | 42 | 10 Hz | 0.4 | 0.2 |
| `LoopStatus`, `LinkStatus` | 85, 41 | 1 Hz | 0.1 | 0.1 |
| **Total, FW-2** | | | **120.6** | **60** |

FW-3 WP8 adds the flight core's telemetry and halves the actuator stream (`fc-frame`'s `full_stream_fits_the_link` counts it):

| Change | Bytes | Rate | kB/s | % of 2 Mbaud |
|---|---|---|---|---|
| `ActuatorCommand` 1 kHz → 500 Hz | 50 | −500 Hz | −25.0 | −12.5 |
| `VehicleState` | 125 | 100 Hz | 12.5 | 6.3 |
| `FlightMode` + `ModeLogicStatus` | 22 + 57 | 100 Hz worst (on-change cap), 10 Hz typical | 7.9 | 4.0 |
| `RateCtrlStatus`, `AttCtrlStatus`, `PosCtrlStatus`, `AllocationStatus` | 76 + 37 + 77 + 20 | 50 Hz | 10.5 | 5.3 |
| `HomePosition` | 37 | 1 Hz | 0.04 | 0.0 |
| **Total, FW-3** | | | **126.5** | **63** |

Without halving the actuator stream the worst case would be ~76 %. `AllocLog` (83 B) isn't sent; at 50 Hz it would add 2 %.

At the old 921600 baud the same stream is 131 %, and 90 % with the actuator command decimated to 250 Hz, so the baud went up instead (WP5 options, in order: 2 Mbaud, decimate, USB CDC). `ActuatorFeedback` (56 B, bidirectional DShot, not sent yet) would add 28 % at 1 kHz: decimate it, or move to USB CDC (M6), when it lands. The fallback if the ST-LINK can't carry 2 Mbaud cleanly is `ACTUATOR_LINK_DIV = 4` in `main.rs` and 921600 on both ends.

## Round trip (M6 WP0)
Measured 2026-11-23 on the ST-LINK V3 VCP at 2 Mbaud, macOS, with `fc-link rtt` against the board's `link_rtt` example (an echo on USART3 that answers as soon as a request's delimiter arrives; no topic bus or control step). Requests and replies are the worst-case HIL frames: 61 B (`ImuSample`) up, 50 B (`ActuatorCommand`) down. 30 s per run, logs in `tools/fc-link/logs/m6-wp0/`.

| Mode | Replies | Lost / bad | min | p50 | p90 | p99 | p99.9 | max |
|---|---|---|---|---|---|---|---|---|
| Lockstep (next request on reply) | 39 221 | 0 / 0 | 674 µs | 748 µs | 786 µs | 886 µs | 1.65 ms | 25.1 ms |
| Stream, 1 kHz | 30 000 | 0 / 0 | 650 µs | 799 µs | 860 µs | 931 µs | 8.7 ms | 20.1 ms |
| Lockstep, 20 B up / 12 B down (10 s) | 27 140 | 0 / 0 | 223 µs | 371 µs | 394 µs | 508 µs | 1.06 ms | 8.9 ms |

- Lockstep reaches 1 307 steps/s (1.31× real time at 1 kHz) on the transport alone. Of the 748 µs median, ~555 µs is the bytes on the wire at 2 Mbaud (111 B × 5 µs); the rest is USB and the OS. Smaller frames scale it down (2.7× real time at 32 B).
- In the 1 kHz stream 0.84 % of replies took longer than 1 ms, with a tail to 20 ms that has no lost bytes behind it: macOS scheduling, not the link.
- Decision (FW-4 question 2): lockstep HIL stays on the ST-LINK VCP. Native USB CDC (12 Mbit/s, less wire time) is only worth it if WP7's real-time paced run needs the margin.

`fc-link` measures the real load every second (`link ... kB/s ... %`) and prints the mean and the worst second at the end; `LinkStatus.bytes_sent` against the bytes it received gives "lost bytes" between the UART and the PC.

Example, the `LinkStatus { t_us: 1000000, frames_sent: 1000, imu_missed: 0, tx_errors: 0, actuator_missed: 0, bytes_sent: 50000 }` frame:
```
raw:  F0 00 C0 84 3D E8 07 00 00 00 D0 86 03 81 41
wire: 02 F0 06 C0 84 3D E8 07 01 01 06 D0 86 03 81 41 00
```
`fc-frame`'s `golden_frame` test pins this.

## What the firmware sends
| Message | ID | Rate | Notes |
|---|---|---|---|
| `ImuSample` | 0x01 | every sample on the bus (1 kHz) | ICD-001. FW-1 WP7 sends a placeholder (`valid` false) until the WP4 driver exists |
| `LinkStatus` | 0xF0 | 1 Hz | Below |
| `GpsFix` | 0x04 | every fix on the bus (10 Hz) | ICD-001. From FW-1 WP5 |
| `MagSample` | 0x02 | every sample on the bus (100 Hz) | ICD-001. From FW-1 WP6 |
| `BaroSample` | 0x03 | every sample on the bus (50 Hz) | ICD-001. From FW-1 WP6b |
| `LoopStatus` | 0x60 | 1 Hz | Control-loop health, below. From FW-2 WP1 |
| `BenchStatus` | 0x61 | 10 Hz, plus at once on every bench event | Bench arming gate, below. From FW-2 WP4. `fc-link` writes `bench.csv` |
| `ActuatorCommand` | 0x30 | every `ACTUATOR_LINK_DIV`th control step (2 since FW-3 WP8, ~489 Hz; 1 in FW-2) | ICD-004. From FW-2 WP5. `fc-link` writes `actuator.csv` |
| `RcInput` | 0x05 | at most 50 Hz (newest after ≥ 20 ms), plus at once whenever `valid` or `failsafe` changes | ICD-001. From FW-2 WP3; the bus carries every frame (ELRS 50-500 Hz), the link is decimated to fit. `fc-link` writes `rc.csv` |
| `VehicleState` | 0x20 | every 10th control step (~98 Hz) | ICD-002, the estimator's output. FW-3 WP8. `fc-link` writes `state.csv`, with `roll_deg`, `pitch_deg`, `yaw_deg` added (ZYX from `q_nb`) |
| `FlightMode`, `ModeLogicStatus` | 0x22, 0x2C | together, on a change of a discrete field (at most every 10 ms) and every 100 ms | ICD-003, mode logic. FW-3 WP8. `mode.csv`, `mode_logic.csv`. "Discrete" = mode, armed, flags, failsafe reason, requested mode, RC state, arm checks, landed, holds, RTL phase (`fc_core::telemetry`) |
| `RateCtrlStatus`, `AttCtrlStatus`, `PosCtrlStatus`, `AllocationStatus` | 0x28, 0x2A, 0x2B, 0x27 | every 20th control step, on the position step (~49 Hz) | ICD-003. FW-3 WP8. `rate_ctrl.csv`, `att_ctrl.csv`, `pos_ctrl.csv`, `alloc_status.csv` |
| `HomePosition` | 0x21 | on a change and every 1 s | ICD-002. FW-3 WP8. `home.csv` |
| `ParamStatus`, `ParamInfo`, `ParamValue`, `ParamAck` | 0x63-0x66 | only when asked | "Parameters" below. M7, F767ZI |
| Other ICD-001 messages | | as their drivers publish them | |

One frame is in flight at a time. If the UART is still busy when a newer IMU sample or actuator command is published, the older one is never sent; the board counts it in `LinkStatus.imu_missed` or `actuator_missed`.

Send priority (FW-2 WP6): when several frames are waiting, `ImuSample` goes first, then `ActuatorCommand`, then the other sensor and status frames, then the flight-core telemetry (FW-3 WP8), then parameter answers (M7). A per-step stream can then only be held up by one other frame (at most 125 B, a `VehicleState`, ~0.63 ms at 2 Mbaud; 83 B before FW-3), never by a whole burst. Before WP6 the actuator stream came last, and the 1 Hz burst (`LinkStatus`, `LoopStatus`, a `MagSample` and an `RcInput` all within ~1 ms of each whole second, ~240 B) occasionally kept the link busy for more than one control period, so one command was overwritten.

## LinkStatus (1 Hz)
| Field | Type | Unit | Notes |
|---|---|---|---|
| `t_us` | u64 | µs | Board time when sent |
| `frames_sent` | u32 | count | Since boot, wraps. Excludes this frame |
| `imu_missed` | u32 | count | `ImuSample`s published but not sent (link busy). Since boot, wraps |
| `tx_errors` | u32 | count | Frames that failed to encode or to send. Since boot, wraps |
| `actuator_missed` | u32 | count | `ActuatorCommand`s the link meant to send (every `ACTUATOR_LINK_DIV`th) but skipped because it was busy. Since boot, wraps. FW-2 WP5 |
| `bytes_sent` | u32 | bytes | Bytes handed to the UART, delimiters included, this frame excluded. Since boot, wraps. `fc-link` compares it with what arrived ("lost bytes"). FW-2 WP5 |

## LoopStatus (1 Hz)
From the control task (`fsw/boards/nucleo-h723zg/src/control.rs`, FW-2 WP1). Counters are cumulative since boot and wrap; times are for the last second unless noted. `fc-link` writes it to `loop_status.csv`.

| Field | Type | Unit | Notes |
|---|---|---|---|
| `t_us` | u64 | µs | Board time when the window closed |
| `steps` | u32 | count | Control steps, one per `ImuSample` |
| `missed` | u32 | count | `ImuSample`s the loop never stepped on (busy when the next arrived) |
| `overruns` | u32 | count | Steps longer than the step budget (`control::STEP_BUDGET_US`, 200 µs) |
| `imu_timeouts` | u32 | count | No `ImuSample` for 5 ms; the loop commanded the motors off |
| `dt_rejects` | u32 | count | Steps whose sample-time `dt` was outside 250-5000 µs (used the nominal 1 ms) |
| `rate_hz` | f32 | Hz | Steps per second (~978 with the ICM's clock) |
| `step_mean_us`, `step_max_us` | f32 | µs | Loop wake → `ActuatorCommand` published |
| `latency_max_us` | f32 | µs | IMU INT1 edge → `ActuatorCommand` published |
| `run_step_max_us` | f32 | µs | Worst step since boot |
| `stage_max_us` | [f32;6] | µs | Worst time per stage: estimator, mode logic, position, attitude, rate, allocation |

## BenchStatus (10 Hz and on events)
From the bench arming gate (`fsw/crates/fc-core/src/bench.rs`, FW-2 WP4), run by the control task.

| Field | Type | Unit | Notes |
|---|---|---|---|
| `t_us` | u64 | µs | Board time |
| `state` | u8 | | `BenchState`: 0 disarmed, 1 armed with RC throttle passthrough, 2 armed with a motor test running, 3 armed behind the flight core (FW-3 WP8: the motors get the core's command while mode logic is armed too, DShot 0 otherwise) |
| `props_off_ack` | bool | | A `PropsOffAck` arrived since boot |
| `rc_ok` | bool | | `RcInput` valid, not failsafe, younger than 250 ms |
| `arm_switch` | bool | | Arm channel (`rc.map[4]`) above +0.5 |
| `throttle` | f32 | 0..1 | Throttle stick (0 when RC isn't usable) |
| `passthrough` | f32 | 0..1 | Motor command sent to every motor in passthrough (= throttle × 0.20); 0 behind the flight core |
| `test_motor` | u8 | | Running test: ICD-005 motor number (1-based), 0 = none |
| `test_value` | f32 | 0..1 | Running test: motor command |
| `test_left_ms` | u16 | ms | Running test: time left |
| `last_event` | u8 | | `BenchEvent` (`fc_msgs::system`): 1 props-off ack, 2 armed, 11-14 arm refused (throttle, no props-off ack, overruns, parameters not settled), 20-24 disarmed (switch, RC lost, overruns, link timeout, IMU timeout), 30-35 motor test started / done / stopped / refused (disarmed, bad motor, throttle) |
| `events` | u32 | count | Events since boot; a change means a new event even if `last_event` repeats |

## PC → board (uplink, FW-2 WP4)
Same frame and CRC as above, link-control IDs. The board only acts on these through the bench arming gate; none of them can arm the motors, which takes the RC arm switch. A frame that fails COBS/CRC, has an unknown ID, or a `PropsOffAck` without the magic is dropped. Every good frame refreshes the link-alive time.

| Message | ID | Payload | Board action |
|---|---|---|---|
| `MotorTest` | 0xF1 | `motor` u8 (ICD-005 number, **1-based**: 1 FR, 2 RL, 3 FL, 4 RR), `value` f32 (0..1), `duration_ms` u16 | If armed, `motor` exists and the throttle stick is low: that motor at `value` (clamped to 0.15) for `duration_ms` (clamped to 3000), the others stopped (DShot 0). Otherwise refused with a `BenchEvent` |
| `MotorTestStop` | 0xF2 | none | Ends a running test; stays armed |
| `PropsOffAck` | 0xF3 | `magic` u32 = 0x50524F50 ("PROP") | Allows arming for the rest of this boot |
| `LinkHeartbeat` | 0xF4 | `pc_ms` u32 | None besides link-alive. `fc-link` sends one every 100 ms; a motor test with no uplink frame for 500 ms disarms the gate |

M6 adds `HilControl` (0xF5) and the ICD-001 messages as uplink frames; only `hil` builds act on them ("HIL" below). The board's uplink deframer is sized by `fc_frame::UPLINK_WIRE_LEN`, which since M6 is set by `RcInput` (83 B).

## Parameters (M7)
Reads and changes the vehicle configuration (ICD-005 "Storage"). Request and answer: the board sends nothing by itself. Board side `fc_core::param_server` and `params.rs` (F767ZI); PC side `fsw/crates/fc-param-client`, used by `fc-link param` and `fc-hil`.

A parameter is addressed by its index in the board's table, one element per frame, every value as `f64` (exact for `f32`, `u8` and `bool`). The PC gets names, types, limits and defaults from the board. An index only means something for one table, so writes and commands carry the table's ID and the board refuses any other.

**PC → board**

| Message | ID | Payload | Answer |
|---|---|---|---|
| `ParamRequest` | 0xF6 | `what` u8, `first` u16, `count` u16 | `what` 0: one `ParamStatus`. 1: one `ParamInfo` per parameter from `first` on. 2: one `ParamValue` per element. Ends early at the end of the table |
| `ParamWrite` | 0xF7 | `table` u32, `index` u16, `element` u8, `value` f64 | `ParamAck`. Changes the staged set only, so it is allowed while armed |
| `ParamCommand` | 0xF8 | `table` u32, `op` u8 | `ParamAck`, then `ParamStatus`. `op` 1 apply, 2 save, 3 discard the staged changes, 4 stage the firmware's defaults, 5 reboot. 1, 2 and 5 only while disarmed (neither the bench gate nor mode logic armed) |

**Board → PC**

| Message | ID | Payload |
|---|---|---|
| `ParamStatus` | 0x63 | `t_us` u64, `table` u32, `count` u16, `staged` bool (written, not applied), `unsaved` bool (applied, not saved), `reboot_needed` bool, `stored` u8 (what the boot found: 0 nothing, 1 loaded, 2 partly usable, 3 unusable), `skipped` u16 (stored parameters dropped), `arming_blocked` bool |
| `ParamInfo` | 0x64 | `index` u16, `name` [u8;24] and `unit` [u8;12] (ASCII, zero-padded), `kind` u8 (0 f32, 1 f64, 2 u8, 3 bool), `len` u8 (elements), `flags` u8 (bit0: takes effect at the next boot), `min` f64, `max` f64 |
| `ParamValue` | 0x65 | `index` u16, `element` u8, `value` f64 (staged), `default` f64 |
| `ParamAck` | 0x66 | `op` u8 (0 = a write), `result` u8, `index` u16 (the parameter concerned, 0xFFFF = none), `element` u8 |

`result`: 0 ok, 1 wrong table, 2 unknown parameter, element or command, 3 not a (whole) number, 4 out of range, 5 the values don't fit together (`index` says where to look), 6 not while armed, 7 save with staged changes, 8 flash error, 9 flash full until the next boot, 10 no storage in this build, 11 the control task didn't answer.

- **Loss.** Every request can be repeated without harm. The PC asks again for the entries that didn't arrive, and repeats a write or command whose `ParamAck` is missing (except a reboot).
- **Load.** Answers have the lowest send priority and wait for the link, so a full listing (about 9 kB) uses only what the telemetry leaves over. They aren't in the link budget.
- **Order.** Values that only fit together (a new frame) are written one by one and checked together on apply.

## HIL (M6)
Hardware in the loop: the Simulink plant on the PC stands in for the sensors and the motors (FW-4 plan, `fw-milestone-4-hil.md`). Same frame, CRC and port as above. The PC side is `fsw/hil` (`fc_hil`, M6 WP3/WP4).

**Builds.** Only firmware built with the board crate's `hil` feature acts on the frames in this section. A flight build drops them like any unknown uplink frame, so it can never be flown by a PC. In a `hil` build the IMU, compass, baro, GPS and RC drivers don't run, and the motor driver sends DShot 0 whatever the core commands. Keep the ESC unpowered anyway.

**Parameters.** A `hil` build flies `CoreParams::hil_quad_x_7in()`: the vehicle, radio channel order and switch slots of `harness_closed_loop`'s `quad_x_7in`, not `radio.toml`'s, because the sticks come from the sim's mission script. That is only the starting point (M7): before a run `fc_hil` stops any session, uploads the parameters that differ from the simulator's and applies them ("Parameters"). They stay in RAM. A `hil` build neither reads nor writes the stored parameters, which belong to the real vehicle, and its values all take effect on apply, `rc.map` included. Home is fixed at the simulator's (`est.home_source` 1); `fc-hil fly --gps-home` takes it from GPS on arming, as flight firmware does. What can't be uploaded (nominal steps, atmosphere) must match, or `fc_hil` refuses to start.

**Uplink messages (PC → board).** The ICD-001 messages, exactly as the drivers would publish them, plus a session control:

| Message | ID | When the PC sends it | Board action (`hil` build, session running) |
|---|---|---|---|
| `HilControl` | 0xF5 | Before the first step (start) and after the last (stop). `command` u8 (1 start, 2 stop), `magic` u32 = 0x48494C21 ("HIL!") | Start: flight core and bench gate back to their boot state, session counters zeroed, `HilStatus` at once. Stop: motors commanded off, flight core and bench gate back to their boot state, sensor frames ignored until the next start, `HilStatus` at once |
| `ImuSample` | 0x01 | Every step (1 kHz), **last** in the step | Published on the IMU topic, which runs one control step (as INT1 does on the bench) |
| `MagSample`, `BaroSample`, `GpsFix` | 0x02, 0x03, 0x04 | On the step the sim samples them (100, 50, 10 Hz) | Published on their topics |
| `RcInput` | 0x05 | When anything but `t_us` changes, at most once every 2 ms (mode logic's period), and at least every 20 ms | Published on the RC topic |
| `BatteryStatus` | 0x40 | When anything but `t_us` changes, and at least every 100 ms | Published on the battery topic |
| `PropsOffAck` | 0xF3 | Once, right after start | The bench gate needs it before it hands the motors to the core (state 3). Safe here: the `hil` build never drives the ESCs |

**Lockstep.** One step is: the due slow-sensor, RC and battery frames, then the `ImuSample`. The board answers with the `ActuatorCommand` of that step; its `t_us` is the `ImuSample`'s (ICD-004), which is how the PC pairs them. The PC sends the next step only after that reply (or gives up after 100 ms and stops the session). Frames within a step arrive in order on one UART, so the slow sensors are on the bus before the IMU sample that consumes them, as in SIL. A frame damaged on the way up gets no reply; the PC may send the step again.

**Time base.** Every `t_us` in the uplink frames is **sim time** (µs from the start of the run, starting at 0 after each `HilControl` start). In a `hil` build the control task passes the step's `ImuSample.t_us` to the flight core and the bench gate as "now", so `dt`, the estimator, mode logic and the RC staleness check all run on sim time, and a slow PC slows the whole vehicle down instead of looking like sensor dropouts. Board time is used only for: the HIL timeout (no `ImuSample` for 500 ms of board time while running: motors off, `HilStatus.timeouts` +1; the bench build's 5 ms IMU timeout is off), the IWDG, `HilStatus.t_us`, and the board's own timing measurements in `LoopStatus` and `HilStatus`.

**Stamps.** The control task takes a slow-sensor, RC or battery message only if it is stamped at most 1 ms after the step's `ImuSample`. That drops what the bus still holds from a longer earlier session, and allows for an IMU model that stamps the middle of its averaging window.

**Board → PC.** As in "What the firmware sends", except: no `ImuSample` echo (the PC made it), `ActuatorCommand` on every step (it is the lockstep reply; `ACTUATOR_LINK_DIV` is 1), and `HilStatus` (0x62) at 1 Hz and after every `HilControl`. The other sensor echoes stay, so a recording of a HIL run reads like a bench run.

| `HilStatus` field | Type | Unit | Notes |
|---|---|---|---|
| `t_us` | u64 | µs | Board time when sent |
| `running` | bool | | Between `HilControl` start and stop |
| `sim_t_us` | u64 | µs | Sim time of the newest `ImuSample` |
| `imu_frames` | u32 | count | `ImuSample` frames this session |
| `other_frames` | u32 | count | Other sensor, RC and battery frames this session |
| `bad_frames` | u32 | count | Uplink frames that failed COBS, CRC, ICD version or payload decoding |
| `dropped` | u32 | count | Frames the board couldn't pass on (queue full), or sensor frames with no session running |
| `timeouts` | u32 | count | HIL timeouts while running |
| `in_to_cmd_mean_us`, `in_to_cmd_max_us` | f32 | µs | Last byte of an `ImuSample` frame received → its `ActuatorCommand` published, this second: the board's share of the round trip |

`FlightMode` keeps its telemetry schedule (on a change, at most every 10 ms, and every 100 ms) and follows its step's `ActuatorCommand`, so the PC matches it to a step by `t_us`. A mode shorter than 10 ms can go unreported; `ActuatorCommand.armed` is exact on every step.

**Budget** (worst-case frames, `fc-frame` tests `hil_uplink_fits_the_link` and `hil_downlink_fits_the_link`, 65 % rule): uplink 107.6 kB/s = **53 %** (IMU 30.5 %, `RcInput` at its 500 Hz cap 20.8 %, the rest 2 %; RC every step would be 74 %, hence the cap); downlink 90.6 kB/s = **45 %**. Each direction of the UART is independent.

**Round trip.** See "Round trip (M6 WP0)": the transport alone allows 1.31× real time in lockstep with these frame sizes.

## Drop accounting
Three counters together show where samples go missing, which is what FW-1 "Done when" item 1 (zero dropped IMU samples over 10 minutes) needs:

| Where | Counted by | How |
|---|---|---|
| Board: link too slow | board, `LinkStatus.imu_missed` | Topic-bus missed count |
| Wire: corrupted bytes | `fc-link`, "bad frames" | COBS, length or CRC failure |
| Wire: dropped bytes | `fc-link`, "lost bytes" | `LinkStatus.bytes_sent` difference minus bytes received between the same two `LinkStatus` frames (FW-2 WP5) |
| Anywhere | `fc-link`, "IMU gaps" | Steps in `ImuSample.t_us` longer than one period (rounded, so jitter isn't a gap) |

## Open items
- [x] PC → board direction for bench commands (FW-2 WP4). HIL (M6) and parameters (M7) added IDs.
- [x] Round trip for lockstep HIL measured (M6 WP0, 2026-11-23, "Round trip" above): p50 748 µs with worst-case frames, 1.31× real time; HIL stays on the VCP.
- [x] ST-LINK V3 VCP throughput at 2 Mbaud measured (FW-2 WP5, 2026-11-16, 300 s, `logs/wp5-2mbaud`): mean 101.3 kB/s (50.6 %), worst second 108.0 kB/s (54.0 %), with `ImuSample` and `ActuatorCommand` at 988 Hz each plus GPS, mag, baro, RC, bench and status. 0 lost bytes, 0 bad frames, 0 IMU gaps, 0 board IMU misses; 2 `actuator_missed` in 296 390 commands (at exactly 258.000 s and 259.000 s board time: the 1 Hz status burst with an `RcInput` frame landing in it; fixed in WP6 by sending IMU and actuator frames first, see "Send priority"). CPU 5.3 % busy. 2 Mbaud stays; decimation and USB CDC aren't needed until `ActuatorFeedback` streams.
