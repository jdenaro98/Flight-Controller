# ICD-007 Engineering Link

Status: draft v0.1 (2026-11-02). Major version 0 (`fc_msgs::ICD_007_MAJOR`).
Producer: firmware `link` task (`fsw/boards/nucleo-h723zg/src/main.rs`); uplink: `tools/fc-link`
Consumer: `tools/fc-link` (PC recorder), later the HIL link (M6); uplink: firmware `uplink` task (`uplink.rs`)
Code: `fsw/crates/fc-frame` (framing), `fsw/crates/fc-msgs` (messages)

The board-to-PC data stream for bench work: sensor logs for Simulink and timing checks. It is **not** the ground-station protocol; that will be MAVLink. defmt over RTT stays the debug log.

## Physical layer
| Item | Value |
|---|---|
| Port | USART3 TX (PD8) → ST-LINK V3 virtual COM port, the same USB cable as flashing. Uplink: ST-LINK VCP → USART3 RX (PD9), DMA1 S7 ring buffer (FW-2 WP4) |
| Format | 921600 baud, 8N1, no flow control (`board::LINK_BAUD`) |
| Direction | Board → PC for data. PC → board for bench commands (FW-2 WP4, below); HIL is added in M6 |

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

Worst-case frame sizes on the wire (delimiter included), from `fc_frame::frame_len`:

| Message | Bytes | At its rate |
|---|---|---|
| `ImuSample` | 61 (typically 53) | 61 kB/s at 1 kHz: **66 %** of 921600 baud |
| `GpsFix` | 63 | 0.6 kB/s at 10 Hz |
| `RcInput` | 83 | largest frame (`fc_frame::MAX_WIRE_LEN`); 4.2 kB/s at the 50 Hz link rate |
| `LinkStatus` | 31 | 1 Hz |

The IMU stream alone takes two thirds of the link. Before adding mag, baro and GPS at full rate, check the total; if it passes ~80 %, raise the baud rate (the ST-LINK V3 VCP goes higher; both ends must change together) or move to USB CDC (M6 plan).

Example, the `LinkStatus { t_us: 1000000, frames_sent: 1000, imu_missed: 0, tx_errors: 0 }` frame:
```
raw:  F0 00 C0 84 3D E8 07 00 00 A2 01
wire: 02 F0 06 C0 84 3D E8 07 01 03 A2 01 00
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
| `RcInput` | 0x05 | at most 50 Hz (newest after ≥ 20 ms), plus at once whenever `valid` or `failsafe` changes | ICD-001. From FW-2 WP3; the bus carries every frame (ELRS 50-500 Hz), the link is decimated to fit. `fc-link` writes `rc.csv` |
| Other ICD-001 messages | | as their drivers publish them | |

One frame is in flight at a time. If the UART is still busy when a newer IMU sample is published, the older one is never sent; the board counts it in `LinkStatus.imu_missed`.

## LinkStatus (1 Hz)
| Field | Type | Unit | Notes |
|---|---|---|---|
| `t_us` | u64 | µs | Board time when sent |
| `frames_sent` | u32 | count | Since boot, wraps. Excludes this frame |
| `imu_missed` | u32 | count | `ImuSample`s published but not sent (link busy). Since boot, wraps |
| `tx_errors` | u32 | count | Frames that failed to encode or to send. Since boot, wraps |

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
| `state` | u8 | | `BenchState`: 0 disarmed, 1 armed with RC throttle passthrough, 2 armed with a motor test running |
| `props_off_ack` | bool | | A `PropsOffAck` arrived since boot |
| `rc_ok` | bool | | `RcInput` valid, not failsafe, younger than 250 ms |
| `arm_switch` | bool | | Arm channel (`rc.map[4]`) above +0.5 |
| `throttle` | f32 | 0..1 | Throttle stick (0 when RC isn't usable) |
| `passthrough` | f32 | 0..1 | Motor command sent to every motor in passthrough (= throttle × 0.20) |
| `test_motor` | u8 | | Running test: ICD-005 motor number (1-based), 0 = none |
| `test_value` | f32 | 0..1 | Running test: motor command |
| `test_left_ms` | u16 | ms | Running test: time left |
| `last_event` | u8 | | `BenchEvent` (`fc_msgs::system`): 1 props-off ack, 2 armed, 11-13 arm refused (throttle, no props-off ack, overruns), 20-24 disarmed (switch, RC lost, overruns, link timeout, IMU timeout), 30-35 motor test started / done / stopped / refused (disarmed, bad motor, throttle) |
| `events` | u32 | count | Events since boot; a change means a new event even if `last_event` repeats |

## PC → board (uplink, FW-2 WP4)
Same frame and CRC as above, link-control IDs. The board only acts on these through the bench arming gate; none of them can arm the motors, which takes the RC arm switch. A frame that fails COBS/CRC, has an unknown ID, or a `PropsOffAck` without the magic is dropped. Every good frame refreshes the link-alive time.

| Message | ID | Payload | Board action |
|---|---|---|---|
| `MotorTest` | 0xF1 | `motor` u8 (ICD-005 number, **1-based**: 1 FR, 2 RL, 3 FL, 4 RR), `value` f32 (0..1), `duration_ms` u16 | If armed, `motor` exists and the throttle stick is low: that motor at `value` (clamped to 0.15) for `duration_ms` (clamped to 3000), the others stopped (DShot 0). Otherwise refused with a `BenchEvent` |
| `MotorTestStop` | 0xF2 | none | Ends a running test; stays armed |
| `PropsOffAck` | 0xF3 | `magic` u32 = 0x50524F50 ("PROP") | Allows arming for the rest of this boot |
| `LinkHeartbeat` | 0xF4 | `pc_ms` u32 | None besides link-alive. `fc-link` sends one every 100 ms; a motor test with no uplink frame for 500 ms disarms the gate |

## Drop accounting
Three counters together show where samples go missing, which is what FW-1 "Done when" item 1 (zero dropped IMU samples over 10 minutes) needs:

| Where | Counted by | How |
|---|---|---|
| Board: link too slow | board, `LinkStatus.imu_missed` | Topic-bus missed count |
| Wire: corrupted bytes | `fc-link`, "bad frames" | COBS, length or CRC failure |
| Anywhere | `fc-link`, "IMU gaps" | Steps in `ImuSample.t_us` longer than one period (rounded, so jitter isn't a gap) |

## Open items
- [x] PC → board direction for bench commands (FW-2 WP4). HIL (M6) and parameter upload will add IDs.
- [ ] Measure the real ST-LINK VCP throughput and pick the final baud rate when more sensors stream.
