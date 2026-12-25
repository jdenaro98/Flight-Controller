# Sensor, ESC and receiver wiring → NUCLEO-F767ZI

This is the physical half of `FlightController.ioc` in this folder (settings in `IOC-SETUP.md`). The `.ioc` says which MCU pin does what; this file says which header pin and sensor lead it goes to. Keep the two in sync. Zio connector pin and D-numbers come from ST UM1974 (NUCLEO-F767ZI, board MB1137), Table 13.

It started as a copy of `hw/nucleo-h723zg/WIRING.md`. The Zio headers carry the same MCU pins on both boards for everything this project uses, with **two differences**:

1. **IMU MOSI moves from D11 (CN7 pin 14) to D22 (CN7 pin 13), the pin beside it.** On this board D11 is PA7 by default (SB121 on, SB122 off), and PA7 is also the Ethernet PHY's RMII_CRS_DV output while JP6 is fitted. The firmware keeps MOSI on PB5, which is D22 here.
2. **The ELRS receiver stays on D0 / D1, but those are PG9 / PG14 (USART6) on this board** instead of PB7 / PB6 (USART1). No rewiring; the firmware moved to USART6. PB7 drives the blue LD2 here.

The bench results at the end are from the H723 and are kept because the sensor findings (slew fix, swapped leads, addresses) still apply; redo the checks in "First power-up checklist" on this board.

## Wiring checklist: do these in order

USB unplugged the whole time. The ESC stays disconnected for this bench check. Pin numbers count from the end of the header marked 1; CN7 and CN10 have odd pins in one column and even pins in the other.

Jumpers as in "Board setup" below.

**Power and ground (CN8, the left-hand power header)**
- [ ] IMU **VCC** → CN8 pin 7 (**3V3**)
- [ ] BMP388 **VIN** → CN8 pin 7 (**3V3**). Leave the breakout's own 3V3 pin unconnected.
- [ ] GPS **5V** → CN8 pin 9 (**5V**)
- [ ] IMU, BMP388 and GPS **GND** → CN8 pin 11 or 13 (**GND**), or CN7 pin 8

**IMU, ICM-42688 (CN7)**
- [ ] SCL / SCLK → **D13**, CN7 pin 10
- [ ] SDO / AD0 → **D12**, CN7 pin 12
- [ ] SDA / SDI → **D22, CN7 pin 13** (not D11, pin 14: on this board D11 is wired to Ethernet)
- [ ] CS → **D10**, CN7 pin 16
- [ ] INT1 → **D9**, CN7 pin 18
- [ ] INT2 / FSYNC → GND, or leave open

**Barometer, BMP388 (CN7)**
- [ ] SCK → **D15**, CN7 pin 2
- [ ] SDI → **D14**, CN7 pin 4
- [ ] SDO, CS, INT → leave unconnected

**GPS + compass, WS-M181**
- [ ] GPS **TX** → **D52**, CN9 pin 4
- [ ] GPS **RX** → **D53**, CN9 pin 6
- [ ] GPS **SCL** → **D15**, CN7 pin 2 (shared with the baro: use a Y-splice or breadboard strip)
- [ ] GPS **SDA** → **D14**, CN7 pin 4 (shared with the baro)
- [ ] PPS, if the module has it → **D40**, CN10 pin 24 (optional)

**RC receiver, ELRS (CN10)**: optional for the sensor check
- [ ] Receiver **5V** → CN8 pin 9, **GND** → CN8 pin 11
- [ ] Receiver **TX** → **D0**, CN10 pin 16
- [ ] Receiver **RX** → **D1**, CN10 pin 14

**Before plugging USB back in**
- [ ] Meter check: no short between 3V3, 5V and GND.
- [ ] Power the GPS alone (5V + GND only), measure its SDA and SCL to GND: expect ~3.3 V. If you see ~5 V, don't connect the BMP388 to the shared I2C lines (it's 3.6 V max).

If the I2C bus is silent, swap the GPS SCL/SDA leads first; if the GPS sends nothing, swap its TX/RX first (both were the culprits on the H723).

The tables below give the same connections with more detail.

## Board setup (jumpers and solder bridges, UM1974 section 6)
Out of the box this board needs no solder work. Check these:

| Jumper / bridge | Set to | Why |
|---|---|---|
| CN4 (two jumpers, ST-LINK) | **Both ON** | ST-LINK programs the on-board MCU |
| JP3 (power source) | **U5V** (pins 3-4) | Powered from the ST-LINK USB, as on the H723 |
| JP1 (PWR-EXT) | **OFF** | Lets the ST-LINK ask the PC for up to 300 mA. If the board browns out or the ST-LINK drops with the GPS and receiver on, power through E5V instead (JP3 pins 1-2) |
| JP5 (IDD) | **ON** | Supplies the MCU |
| JP6 (PA7 ↔ Ethernet RMII_CRS_DV) | Leave as found | Nothing of ours is on PA7 / D11. Never wire anything to D11 |
| JP7 (PB13 ↔ Ethernet RMII_TXD1) | Leave as found | PB13 is unused |
| SB121 / SB122 (D11 = PA7 or PB5) | Leave default (PA7) | MOSI goes to D22 instead, so no rework |
| SB5 / SB6 (ST-LINK VCP on PD8 / PD9) | Default (on) | The engineering link, same as the H723 |
| SB139 (LD2 on PB7) | Default (on) | LD2 is the firmware's yellow LED, blue on this board |
| HSE | Default: 8 MHz MCO from the ST-LINK | Same as the H723 (`HseMode::Bypass`) |

This board's debugger is an **ST-LINK/V2-1**, not the H723's STLINK-V3E. probe-rs and the VCP both work with it; whether its VCP keeps up with the 2 Mbaud engineering link is the first thing to check on the bench (see the checklist).

**Unplug the Nucleo USB while wiring. Every sensor ground goes to a Nucleo GND.**

## Power and ground (Zio CN8, the power header on the left)
| Nucleo pin | Goes to |
|---|---|
| CN8 pin 7 **3V3** | IMU VCC, BMP388 VIN |
| CN8 pin 9 **5V** | GPS 5V |
| CN8 pin 11 / 13 **GND**, or CN7 pin 8 | IMU GND, BMP388 GND, GPS GND |

## IMU: ICM-42688 module on SPI1 (CN7, right column)
| Module pin | Nucleo label | CN7 pin | MCU pin | Function |
|---|---|---|---|---|
| VCC | 3V3 | (CN8-7) | | **3.3 V only** |
| GND | GND | 8 | | |
| SCL / SCLK / SPC | D13 | 10 | PA5 | SPI1_SCK |
| SDO / AD0 | D12 | 12 | PA6 | SPI1_MISO (sensor → MCU) |
| SDA / SDI | **D22** | **13** | PB5 | SPI1_MOSI (MCU → sensor). **Moved from D11 (pin 14)**, see the top |
| CS / NCS | D10 | 16 | PD14 | `IMU_CS`, GPIO, active low |
| INT / INT1 | D9 | 18 | PD15 | `IMU_INT1`, EXTI15 |
| INT2 / FSYNC | GND | | | Unused. Tied to GND on the bench (works); leaving it open is also fine |

- **D11 vs D22:** on this board D11 is PA7 (Ethernet), so MOSI goes on D22: CN7 pin 13, the pin beside D11 in the same row of CN7 (odd column). On the H723, MOSI on PA7 gave all-0x00 reads; expect the same here if it lands on D11.
- **No CS pin:** if the module has no CS pin broken out, it's I2C-only, and the IMU driver (FW-1 WP4) would have to use I2C instead.
- **No pull-ups:** none are needed on SPI. INT1 is push-pull.
- **Short wires:** keep the SPI wires short. Run a GND wire next to SCK and MISO (CN7 pin 8 is right beside D13), and keep the SCK and MISO wires apart.
- **Slew setting:** the firmware must slow the IMU's SPI output edges or every read is corrupted. See the IMU note under Bench results.

## Barometer: BMP388 breakout on I2C1 (CN7, right column)
The BMP388 breakout used here is labeled VIN, 3V3, GND, SCK, SDO, SDI, CS, INT. It uses the Adafruit-style layout: an on-board regulator, and pull-ups on SCK, SDI, CS and SDO.

| Breakout pin | Nucleo label | CN7 pin | MCU pin | Function |
|---|---|---|---|---|
| VIN | 3V3 | (CN8-7) | | Supply input |
| 3V3 | (nothing) | | | Regulator **output**; leave unconnected |
| GND | GND | 8 | | |
| SCK | D15 | 2 | PB8 | I2C1_SCL |
| SDI | D14 | 4 | PB9 | I2C1_SDA |
| SDO | (nothing) | | | Pulled high on the board, giving address **0x77**. Wire it to GND only if you want 0x76 |
| CS | (nothing) | | | Pulled high on the board, selecting I2C mode. If the I2C scan finds no baro, tie CS to 3V3 (clone boards may lack the pull-up) |
| INT | (nothing) | | | Not used in FW-1 |

## GPS: Walksnail WS-M181 (u-blox M10 + QMC5883 compass)
| GPS wire | Nucleo label | Connector | MCU pin | Function |
|---|---|---|---|---|
| 5V (VCC) | 5V | CN8 pin 9 | | The module has its own 3.3 V regulator |
| GND | GND | CN8 pin 11 | | |
| TX | D52 | CN9 pin 4 | PD6 | USART2_RX (GPS TX → MCU RX) |
| RX | D53 | CN9 pin 6 | PD5 | USART2_TX (MCU TX → GPS RX) |
| SCL | D15 | CN7 pin 2 | PB8 | Shares I2C1 with the BMP388 |
| SDA | D14 | CN7 pin 4 | PB9 | Shares I2C1 with the BMP388 |
| PPS (if it has one) | D40 | CN10 pin 24 | PE10 | `GPS_PPS`, EXTI10, optional |

- **TX/RX cross over.** If you get no bytes at all, swap these two first.
- **Morpho pins:** D52, D53 and D40 are on the Zio extension headers (CN9 and CN10). The same MCU pins are also on the morpho headers.
- **Shared I2C pins:** two wires land on D14 and two on D15. Use a small breadboard strip or a Y-splice rather than stacking jumpers.

## I2C pull-ups (the one thing to check with a meter)
I2C1 needs pull-ups to 3.3 V, and the Nucleo has none on PB8/PB9.
1. Most BMP388 breakouts and the WS-M181 have their own. Two sets in parallel are fine at 400 kHz (for example, 10 kΩ ∥ 4.7 kΩ ≈ 3.2 kΩ).
2. If neither has them, add **4.7 kΩ from SCL to 3V3 and 4.7 kΩ from SDA to 3V3** (2.2 kΩ if the wires are long).
3. **Check the voltage before connecting the BMP388.** Power the GPS from 5 V on its own, then measure SDA and SCL to GND. You should see about 3.3 V (the bench measured 3.3 V). If you see ~5 V, the GPS pulls its I2C lines up to 5 V. That won't hurt the STM32, since PB8/PB9 are 5 V-tolerant, but **it will damage the BMP388 (3.6 V max)**. In that case don't share the bus: move the baro to SPI4 (already reserved) or add a level shifter.

## Voltage-level summary
| Device | Supply | Logic level | Risk |
|---|---|---|---|
| ICM-42688 | 3.3 V | 3.3 V | **Never 5 V** on VCC if the module has no regulator (3.6 V abs max) |
| BMP388 | 3.3 V | 3.3 V | 3.6 V max on any pin; see the pull-up check |
| WS-M181 | 5 V | 3.3 V UART + I2C | Confirm the I2C idle level as above |
| STM32F767 pins used | | 3.3 V | Treat all of them as 3.3 V only. PB8/PB9 are 5 V-tolerant, but PA5 (SCK) is not, so never put a 5 V signal on the SPI lines |

## FW-2: ESC outputs and the DShot loopback (Zio CN10)
| Signal | Nucleo label | CN10 pin | MCU pin | Function |
|---|---|---|---|---|
| ESC1 (motor 1) | D6 | 4 | PE9 | TIM1_CH1, DShot600 |
| ESC2 (motor 2) | D5 | 6 | PE11 | TIM1_CH2 |
| ESC3 (motor 3) | D3 | 10 | PE13 | TIM1_CH3 |
| ESC4 (motor 4) | D38 | 28 | PE14 | TIM1_CH4 |
| ESC GND | GND | | | **Must** be tied to a Nucleo GND |
| Loopback capture | D32 | 29 | PA0 | TIM2_CH1, only for `examples/dshot_loopback.rs` |

- **Never** wire the ESC's BAT pad to the Nucleo. Props off for all of FW-2.
- **Loopback self-test:** unplug the ESC signal wires, put one jumper from the motor pin under test to PA0, and run `cargo run --release --example dshot_loopback`. It sends real throttle values, which is why the ESC must be off the pins.
- The main firmware sends DShot 0 (motor stop) on all four pins at ~1 kHz while disarmed, which is what an ESC needs to see before it arms.

## FW-2: RC receiver, RadioMaster ELRS (CRSF, Zio CN10)
| Receiver pad | Nucleo label | CN10 pin | MCU pin | Function |
|---|---|---|---|---|
| 5V | 5V | (CN8-9) | | Check the receiver's label; ELRS receivers take 5 V |
| GND | GND | (CN8-11) | | Must share the Nucleo GND |
| TX | D0 | 16 | PG9 | USART6_RX (receiver TX → MCU RX), 420000 baud |
| RX | D1 | 14 | PG14 | USART6_TX (MCU TX → receiver RX), unused until CRSF telemetry |

- **TX/RX cross over**, as with the GPS. If `rc:` logs "nothing from the receiver", swap these two first.
- The receiver's UART is 3.3 V logic, so no level shifting is needed.
- Bench-verified 2026-11-12: ELRS 250 Hz (~243 channel frames/s), LQ 100 %, no UART errors. Arm is AUX1 (channel 5); the rest of the channel assignment is `fsw/crates/fc-firmware/radio.toml`.

## Don't wire to these
| Pins | Used by |
|---|---|
| PA7 (= D11), PC1, PC4, PC5, PA1, PA2, PG11, PG13, PB13 | Ethernet |
| PB0, PB7, PB14 | LEDs |
| PA9, PA10, PA11, PA12, PG6, PG7 | USB OTG FS |
| PC13 | User button |
| PA13, PA14, PB3 | Debug |
| PD8, PD9 | ST-LINK serial, our telemetry link |

## Bare-board results on the F767 (2026-12-04, nothing wired)
- **Boot:** "NUCLEO-F767ZI up", reset cause software, 216 MHz (APB1 54 MHz, APB2 108 MHz) from the 8 MHz ST-LINK MCO.
- **Ran about 70 s:** no panics, HardFaults or watchdog resets. IMU, baro, mag, GPS and RC log init or timeout errors and retry, as expected with nothing wired.
- **CPU:** about 5.7 % busy, IMU executor about 1 %. No control steps ran because there's no IMU, so this is not the real load.
- **Motors:** DShot600 at about 800 frames/s, every command 0, disarmed. 0 DMA timeouts, worst frame 64 µs.
- **Link through the ST-LINK/V2-1 at 2 Mbaud (`fc-link`, 60 s):** 0 bytes lost, 0 bad frames, 0 ICD mismatches, 2.8 % load. Still to redo with the IMU stream on, at full link load.

## First power-up checklist
1. **Before powering:** check continuity on each wire with a meter, and make sure there's no short between 3V3, 5V and GND.
2. **Plug in USB.** The 3V3 rail should read 3.3 V and the 5V rail about 5 V. The WS-M181 has no LED, so check it with the GPS UART test.
3. **I2C scan:** the firmware scan should show **0x77** (BMP388) and **0x0D** (QMC5883L compass; 0x2C would mean a QMC5883P).
4. **IMU:** `WHO_AM_I` should read **0x47**, after the slew setting below.
5. **GPS:** raw bytes at 115200 baud on USART2.

## First power-up on the F767: extra checks
1. **Before flashing:** jumpers as in "Board setup".
2. **Engineering link:** run the main firmware with `fc-link` for a few minutes and check the link status for lost bytes and bad frames at 2 Mbaud, through the ST-LINK/V2-1. If it drops bytes, fall back to 921600 (`LINK_BAUD` in `board.rs` and `fc-link --baud`) and trim the stream, or use a USB-UART adapter on a spare UART.
3. **Timing:** at 216 MHz instead of 520 MHz expect CPU load around 13 % (5.5 % on the H723) and IMU edge → publish around 95 µs (80 µs; most of it is the SPI read, now 13.5 MHz instead of 16.25 MHz). Both well inside budget; record the real numbers in `docs/`.

## Bench results from the H723 (2026-10-30)
- **I2C1 (PB8/PB9):** BMP388 at **0x77** (chip ID 0x50), compass at **0x0D = QMC5883L** (chip ID 0xFF). The bus was silent earlier because SCL and SDA were swapped on the GPS lead.
- **GPS:** USART2 at **115200 8N1**, sending NMEA plus UBX NAV-PVT at 10 Hz out of the box. No fix indoors. MCU TX → GPS RX is not tested yet.
- **IMU (SPI1):**
  - **Wiring:** as in the table above, it works.
  - **Default slew corrupts reads:** with the chip's default SPI output slew (DRIVE_CONFIG 0x13, SPI_SLEW_RATE = 101, <2 ns) every read was corrupted. WHO_AM_I read 0x4C instead of 0x47.
  - **Driver fix:** the driver must write **DRIVE_CONFIG = 0x03 right after soft reset** (slew 011, 4-12 ns).
  - **Tested:** 0x03 is clean at 0.5-16 MHz with both MCU pin speeds, and 0x04 is also clean. The slower settings (000/001) fail at 8-16 MHz.
  - **Genuine part:** marking I428P, accel |a| = 1.004 g at rest.
- **Bring-up examples used:** `i2c_scan`, `gps_raw`, `qmc_raw`, `imu_whoami`, `imu_slew` in `fsw/boards/nucleo-f767zi/examples/` (ported copies).
- **Bring-up gotchas:** the compass SCL/SDA leads were swapped once (silent bus), and the IMU needs the slew setting above.
