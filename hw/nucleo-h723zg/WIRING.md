# FW-1 sensor wiring: IMU, GPS, barometer → NUCLEO-H723ZG

This is the physical half of `FlightController.ioc` in this folder. The `.ioc` says which MCU pin does what; this file says which header pin and sensor lead it goes to. Keep the two in sync. Bench-verified 2026-10-30 (see the end). Zio connector pin and D-numbers come from ST UM2407 (Rev 2), Tables 18-21.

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
| SDA / SDI | D11 | 14 | PB5 | SPI1_MOSI (MCU → sensor) |
| CS / NCS | D10 | 16 | PD14 | `IMU_CS`, GPIO, active low |
| INT / INT1 | D9 | 18 | PD15 | `IMU_INT1`, EXTI15 |
| INT2 / FSYNC | GND | | | Unused. Tied to GND on the bench (works); leaving it open is also fine |

- **D11:** on this board D11 is PB5 by default (solder bridges SB35 on, SB33 off); with MOSI on PA7 the bench reads were all 0x00. Don't move it to PA7, which is used by Ethernet.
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
| STM32H723 pins used | | 3.3 V | Treat all of them as 3.3 V only. PB8/PB9 are 5 V-tolerant, but PA5 (SCK) is not, so never put a 5 V signal on the SPI lines |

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
| TX | D0 | 16 | PB7 | USART1_RX (receiver TX → MCU RX), 420000 baud |
| RX | D1 | 14 | PB6 | USART1_TX (MCU TX → receiver RX), unused until CRSF telemetry |

- **TX/RX cross over**, as with the GPS. If `rc:` logs "nothing from the receiver", swap these two first.
- The receiver's UART is 3.3 V logic, so no level shifting is needed.
- Bench-verified 2026-11-12: ELRS 250 Hz (~243 channel frames/s), LQ 100 %, no UART errors. Arm is AUX1 (channel 5); the rest of the channel assignment is `fsw/crates/fc-firmware/radio.toml`.

## Don't wire to these
| Pins | Used by |
|---|---|
| PA7, PC1, PC4, PC5, PA1, PA2, PG11, PG13, PB13 | Ethernet |
| PB0, PE1, PB14 | LEDs |
| PC13 | User button |
| PA13, PA14, PB3 | Debug |
| PD8, PD9 | ST-LINK serial, our telemetry link |

## First power-up checklist
1. **Before powering:** check continuity on each wire with a meter, and make sure there's no short between 3V3, 5V and GND.
2. **Plug in USB.** The 3V3 rail should read 3.3 V and the 5V rail about 5 V. The WS-M181 has no LED, so check it with the GPS UART test.
3. **I2C scan:** the firmware scan should show **0x77** (BMP388) and **0x0D** (QMC5883L compass; 0x2C would mean a QMC5883P).
4. **IMU:** `WHO_AM_I` should read **0x47**, after the slew setting below.
5. **GPS:** raw bytes at 115200 baud on USART2.

## Bench results (2026-10-30)
- **I2C1 (PB8/PB9):** BMP388 at **0x77** (chip ID 0x50), compass at **0x0D = QMC5883L** (chip ID 0xFF). The bus was silent earlier because SCL and SDA were swapped on the GPS lead.
- **GPS:** USART2 at **115200 8N1**, sending NMEA plus UBX NAV-PVT at 10 Hz out of the box. No fix indoors. MCU TX → GPS RX is not tested yet.
- **IMU (SPI1):**
  - **Wiring:** as in the table above, it works.
  - **Default slew corrupts reads:** with the chip's default SPI output slew (DRIVE_CONFIG 0x13, SPI_SLEW_RATE = 101, <2 ns) every read was corrupted. WHO_AM_I read 0x4C instead of 0x47.
  - **Driver fix:** the driver must write **DRIVE_CONFIG = 0x03 right after soft reset** (slew 011, 4-12 ns).
  - **Tested:** 0x03 is clean at 0.5-16 MHz with both MCU pin speeds, and 0x04 is also clean. The slower settings (000/001) fail at 8-16 MHz.
  - **Genuine part:** marking I428P, accel |a| = 1.004 g at rest.
- **Bring-up examples used:** `i2c_scan`, `gps_raw`, `qmc_raw`, `imu_whoami`, `imu_slew` in `fsw/boards/nucleo-h723zg/examples/`.
- **Bring-up gotchas:** the compass SCL/SDA leads were swapped once (silent bus), and the IMU needs the slew setting above.
