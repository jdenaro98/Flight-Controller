# ICD-001 Sensor Bus

Status: draft v0.1
Producer: `sensor_models` (sim) / drivers (target) / HIL link (PC -> board)

In HIL (M6) the PC sends these messages to a `hil` build of the firmware as uplink frames, with sim time in `t_us`; the rules (order within a step, `RcInput` and `BatteryStatus` on change) are in ICD-007 "HIL".
Consumer: `fsw_estimator`, `fsw_mode_logic` (health only), logger

Simulink buses: `ImuSample`, `MagSample`, `BaroSample`, `GpsFix` in `models/common/define_buses.m`, produced in sim by `models/sensors/sensor_models.slx` (`sensor_params.m` holds the part numbers and error models).

This is the hardware-abstraction boundary. Every IMU, mag, GPS or baro driver must output exactly these messages, already rotated into body frame `B`, calibrated, and in SI units. The estimator never knows which part number produced them.

## ImuSample (1 kHz)
| Field | Type | Unit | Frame | Notes |
|-------|------|------|-------|-------|
| `t_us` | u64 | µs | | Sample time (mid-point of decimation window) |
| `gyro_b` | [f32;3] | rad/s | B | Filtered/decimated, bias-calibrated (static bias only; estimator owns dynamic bias) |
| `accel_b` | [f32;3] | m/s² | B | Specific force (reads −g on z at rest level: `[0,0,-9.81]`) |
| `gyro_raw_b` | [f32;3] | rad/s | B | Highest-rate sample before the driver's decimation (after the chip's AAF), for notch/FFT and autotune logging. Equals `gyro_b` when the IMU runs at 1 kHz with no decimation |
| `temp_c` | f32 | °C | | Diagnostics, temperature compensation later |
| `clip_count` | u16 | count | | Samples saturated since last message |
| `valid` | bool | | | False if driver detected a fault this period |
| `instance` | u8 | | | 0..N-1, for redundant IMUs later |

## MagSample (50-100 Hz)
| Field | Type | Unit | Frame | Notes |
|-------|------|------|-------|-------|
| `t_us` | u64 | µs | | |
| `field_b` | [f32;3] | G | B | Hard- and soft-iron calibrated. The board applies `cal.mag_*` (ICD-005, M7). The sim adds small residual hard/soft iron |
| `valid` | bool | | | |
| `instance` | u8 | | | External GPS-mast compass is typically instance 0 |

## BaroSample (25-50 Hz)
| Field | Type | Unit | Notes |
|-------|------|------|-------|
| `t_us` | u64 | µs | |
| `pressure_pa` | f32 | Pa | |
| `temp_c` | f32 | °C | |
| `valid` | bool | | |

## GpsFix (5-10 Hz)
| Field | Type | Unit | Frame | Notes |
|-------|------|------|-------|-------|
| `t_us` | u64 | µs | | Time of fix (use receiver time pulse/PPS alignment if available) |
| `lat_rad` | f64 | rad | LLA | f64: f32 gives ~1 m resolution at Earth scale, not enough |
| `lon_rad` | f64 | rad | LLA | |
| `alt_m` | f32 | m | LLA | Above ellipsoid |
| `vel_n` | [f32;3] | m/s | N | |
| `h_acc_m` | f32 | m | | Receiver horizontal accuracy estimate |
| `v_acc_m` | f32 | m | | |
| `s_acc_mps` | f32 | m/s | | Speed accuracy |
| `num_sats` | u8 | | | |
| `fix_type` | u8 | enum | | 0 none, 2 2D, 3 3D, 4 DGPS, 5 RTK float, 6 RTK fixed |
| `valid` | bool | | | |

## RcInput (50-500 Hz, protocol dependent)
Kept here because it's a hardware input with the same abstraction rule (protocol-specific driver, normalized output).
| Field | Type | Unit | Notes |
|-------|------|------|-------|
| `t_us` | u64 | µs | |
| `channels` | [f32;16] | normalized | −1..+1 (throttle 0..1 after mapping in ICD-005 `rc_map`) |
| `rssi` | u8 | % | |
| `failsafe` | bool | | Receiver-reported failsafe |
| `valid` | bool | | False on timeout |

Channel conventions after the driver's mapping (`fsw_mode_logic`, 2026-10-30): roll +1 = right, pitch +1 = stick forward (nose down), yaw +1 = right (clockwise seen from above), throttle 0..1, switches −1..+1. Which channel is which is ICD-005 `rc.map`. Bus `RcInput` in `models/common/define_buses.m`.

`channels` stay in receiver order (channel 1 = index 0); mode logic applies `rc.map`. The driver uses the map only to find the throttle channel, scaled 0..1; every other channel is −1..+1, clipped. CRSF driver (FW-2 WP3, `fc_drivers::crsf`): wire value 172 → −1, 992 → 0, 1811 → +1; `t_us` = time the frame's last byte was read; `rssi` = uplink link quality (%) from `LINK_STATISTICS`; `failsafe` when that quality is 0; `valid` false after 100 ms without a channels frame (ELRS stops sending channels in failsafe), republished every 100 ms while lost, holding the last channels.

## BatteryStatus (10-50 Hz)
Pack voltage from the board's ADC divider (added 2026-10-30 for `fsw_mode_logic`'s battery failsafe). Same abstraction rule: the driver scales to volts.
| Field | Type | Unit | Notes |
|-------|------|------|-------|
| `t_us` | u64 | µs | |
| `voltage_v` | f32 | V | Whole pack |
| `current_a` | f32 | A | NaN without a current sensor |
| `valid` | bool | | False if the ADC reading is out of range. Without a valid reading mode logic runs no battery failsafe |

Bus `BatteryStatus` in `models/common/define_buses.m`. The sim feeds a scripted voltage (the plant's `MotorState.batt_v` is a constant until battery sag is modelled, ICD-006).

## Timing budget (transport delay)
Transport delay is the time from the sample time `t_us` to the message being published into the flight core (ICD-000: delay = publish time − `t_us`). Filter and decimation group delay is not part of this budget; it is a design quantity, listed under Filter delay below. The IMU number was verified on hardware in FW-1 WP8 (2026-11-03, `docs/timing-fw1.md`): INT1 edge to publish 22.8 µs worst, period jitter 16.2 µs worst, 0 dropped samples in 10 minutes.

| Message | Max transport delay (`t_us` -> publish) | Max jitter |
|---------|------------------------------------------|-----------|
| ImuSample | 250 µs | 50 µs |
| MagSample | 5 ms | |
| BaroSample | 10 ms | |
| GpsFix | 200 ms (receiver dependent, estimator must compensate) | |

## Hardware (2026-10)
| Sensor | Part | Notes |
|--------|------|-------|
| IMU | TDK ICM-42688-P (Teyleten breakout) | FW-1 Stage A (`fc_drivers::icm42688`, 2026-11-03): 1 kHz ODR, ±2000 dps, ±16 g, INT1 data-ready, one 14-byte SPI burst per sample, chip AAF and UI filter at reset settings. Raw -32768 = no data (`valid` false); ±32767 counts as clipped. Stage B (`init_fifo`/`decimate`, 2026-11-03, now the default): 8 kHz ODR into the FIFO (16-byte packet 3), watermark 8 packets on INT1 (1 kHz), 8:1 boxcar average in the driver, `gyro_raw_b` = newest packet, `t_us` = INT1 edge − 437 µs (window midpoint), `clip_count` = packets with a full-scale axis. Up to 16 waiting packets (one late interrupt) are published as two samples; more is an overrun and flushes the FIFO |
| Mag | QMC5883L on the GPS module (0x0D, chip ID 0xFF, bench 2026-10-30) | FW-1 WP6 (`fc_drivers::qmc5883l`, 2026-11-03): I2C1 at 400 kHz shared with the BMP388, continuous 100 Hz, ±8 G (3000 LSB/G), OSR 512. Polled at 200 Hz and published on each new sample (DRDY), so `t_us` lags the measurement by up to 5 ms. An axis overflow (OVL) makes the sample invalid. Calibrated with `cal.mag_*` (M7, F767ZI; raw until a calibration is stored). Mounted on the GPS mast, so its rotation (`board.mag_rot`) is relative to the body |
| Baro | Bosch BMP388 (breakout at 0x77, chip ID 0x50, bench 2026-10-30) | FW-1 WP6b (`fc_drivers::bmp388`, 2026-11-03): I2C1 shared with the compass, normal mode 50 Hz, pressure ×8, temperature ×1, IIR coefficient 3. Factory calibration read at init; datasheet compensation in f32 (host test: within 0.5 Pa of the f64 reference). Polled at 100 Hz and published when pressure and temperature are both new, so `t_us` lags the conversion by up to 10 ms. Raw 0x800000 (no conversion yet) or a result outside 300-1250 hPa makes the sample invalid |
| GPS | Walksnail WS-M181 (u-blox M10) | FW-1 WP5 (`fc_drivers::ubx`, 2026-11-03): USART2 at 115200, baud found at boot, configured to RAM every boot with CFG-VALSET: UBX only, NAV-PVT 10 Hz, dynamic model airborne <4g, GPS + Galileo + BeiDou (GLONASS off for 10 Hz). `valid` needs gnssFixOK, at least 2D and valid lat/lon. `t_us` is the receive time of the frame (~100 ms latency); PPS (PE10) is logged, not yet used for alignment |

## Filter delay (design value: include in rate-loop design and sim)
Group delay of the IMU signal chain at low frequency, from the modeled AAF (2nd order, 258 Hz, cutoff to be verified against the ICM-42688-P datasheet) and the driver's decimation. It is not budgeted against the transport delay above. The rate loop's phase margin must account for it, and the sim reproduces it (`sensor_models` test 6 measures it against these values).

| Mode | AAF group delay | Decimation window (publish − `t_us`) | Total filter delay |
|------|-----------------|--------------------------------------|--------------------|
| 1 kHz ODR (Stage A) | 672 µs | 0 | 672 µs |
| 8 kHz ODR, 8:1 average (Stage B) | 869 µs | 437 µs | 1306 µs |

`t_us` at the window midpoint already tells the estimator about the decimation part; the AAF part is not timestamped. In the sim, transport delay is zero: messages are published at their sample instant (plus the window for Stage B).

## Open items
- [ ] Confirm ICM-42688-P AAF and UI-filter settings against the datasheet (the sim assumes a 258 Hz 2nd-order AAF) and update the filter-delay table.
- [x] IMU delay budget: the 250 µs covers transport delay only; filter delay is a design value (2026-10-25).
- [x] Decimation: Stage A none (1 kHz ODR), Stage B in the driver (8 kHz FIFO, 8:1 average).
- [x] Baro part: Bosch BMP388 (bus, I2C or SPI, TBD in the board pin plan).
- [ ] QMC5883 variant (L or P): range and sensitivity differ; the sim assumes L.
- [x] GPS receiver: Walksnail WS-M181, u-blox M10, NAV-PVT. Open: whether it exposes PPS for time alignment.
- [ ] Motor vibration in the sim: inject vibration into the IMU from `MotorState` (per-motor ω, ICD-006) so the RPM notch and gyro filtering can be tested. Future work.
