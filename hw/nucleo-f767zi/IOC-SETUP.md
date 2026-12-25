# NUCLEO-F767ZI: CubeMX settings for `FlightController.ioc`

`FlightController.ioc` in this folder was written by hand from these settings (no CubeMX available where it was made), using the key format of CubeMX 6.12 F767 projects. **Open it in CubeMX once, check the items below, and save**: CubeMX recomputes the clock-tree frequencies and fills in anything it considers missing. If it rejects something, the tables below are the source of truth; rebuild that part by hand. Worth a look after opening: the clock tab is all green at 216 MHz with over-drive on, the DMA tab lists the 11 streams below, and the pinout shows no conflicts.

The `.ioc` is a planning file (pins, clock tree, DMA, MPU), as it was for the H723; the firmware is `fsw/boards/nucleo-f767zi` and does not use generated code. Build it to match the table in `fsw/boards/nucleo-f767zi/src/board.rs`, and save it as `hw/nucleo-f767zi/FlightController.ioc`.

## 1. New project
- **File > New Project > Board Selector**: `NUCLEO-F767ZI`.
- "Initialize all peripherals with their default mode?" → **No**. The default turns on Ethernet (which owns PA7, PB13 and others) and puts USART/I2C on the wrong pins. You still get the board's pin labels.
- If CubeMX offers to enable the MPU/caches defaults, accept, then edit them as in step 4.

## 2. System core
| Item | Setting |
|---|---|
| RCC > HSE | **BYPASS Clock Source** (the ST-LINK feeds 8 MHz MCO into PH0) |
| RCC > LSE | Disable (not used) |
| SYS > Debug | **Serial Wire** (PA13/PA14; PB3 left free for SWO) |
| SYS > Timebase | SysTick (irrelevant to the Rust build) |
| IWDG | **Activated** (prescaler/reload don't matter; the firmware sets them) |
| NVIC > Priority group | 4 bits pre-emption, 0 bits sub-priority |

## 3. Clock configuration tab
| Box | Value |
|---|---|
| Input frequency | 8 MHz |
| PLL source mux | HSE |
| /M | 4 |
| ×N | 216 |
| /P | 2 → **216 MHz** |
| /Q | 9 → 48 MHz (USB) |
| System clock mux | PLLCLK |
| AHB prescaler | /1 → HCLK **216 MHz** |
| APB1 prescaler | /4 → **54 MHz** (APB1 timers 108 MHz) |
| APB2 prescaler | /2 → **108 MHz** (APB2 timers 216 MHz) |

CubeMX should turn on **Power Over-Drive** (RCC parameters) and pick 7 flash wait states by itself at 216 MHz; check both. Nothing should be red.

## 4. CORTEX_M7
| Item | Setting |
|---|---|
| CPU ICache | Enabled |
| CPU DCache | Enabled |
| MPU control | Background region privileged access only + MPU enabled |
| MPU region 0 | ST's default background region: enable, base 0x00000000, size 4 GB, sub-region disable 0x87, TEX level 0, no access, instruction access disabled, shareable, not cacheable, not bufferable |
| MPU region 1 | enable, **base 0x2007C000, size 16 KB** (SRAM2, the `.dma_buffers` region), TEX level 1, **not cacheable, not bufferable**, shareable, full access, instruction access disabled |

On the H723 region 1 was 0x30000000 / 32 KB (D2 SRAM). Must match `memory.x` and `fsw/crates/fc-firmware/src/chip/f767.rs`.

## 5. Pins and peripherals
CubeMX often picks a different default pin for a signal. For each row, click the **pin** in the chip view and pick the signal, or check the pin in the peripheral's GPIO Settings tab afterwards.

| Function | Peripheral / mode | Pins | Settings | DMA |
|---|---|---|---|---|
| IMU | SPI1, Full-Duplex Master, Hardware NSS **disabled** | SCK **PA5**, MISO **PA6**, MOSI **PB5** (CubeMX defaults MOSI to PA7: move it) | 8 bit, MSB first, CPOL **High**, CPHA **2 Edge** (mode 3), prescaler **8** → 13.5 Mbit/s | SPI1_RX **DMA2 Stream 0**, SPI1_TX **DMA2 Stream 3** |
| IMU chip select | GPIO_Output, label `IMU_CS` | PD14 | Output level **High**, speed Very High | |
| IMU data ready | GPIO_EXTI15, label `IMU_INT1` | PD15 | Rising edge, pull-down | |
| GPS | USART2, Asynchronous | TX **PD5**, RX **PD6** (CubeMX defaults to PA2/PA3; PA2 is Ethernet: move it) | 115200 8N1 | USART2_RX **DMA1 Stream 5**, USART2_TX **DMA1 Stream 6** |
| GPS PPS | GPIO_EXTI10, label `GPS_PPS` | PE10 | Rising edge, pull-down | |
| Compass + baro | I2C1, I2C | SCL **PB8**, SDA **PB9** (CubeMX defaults to PB6/PB7: move it) | Fast mode 400 kHz, no internal pull-ups | I2C1_RX **DMA1 Stream 0**, I2C1_TX **DMA1 Stream 7** |
| Engineering link (ST-LINK VCP) | USART3, Asynchronous | TX PD8, RX PD9 | **2000000** 8N1, RX pull-up | USART3_RX **DMA1 Stream 1**, USART3_TX **DMA1 Stream 3** |
| RC receiver (CRSF) | **USART6**, Asynchronous (was USART1 on the H723) | TX **PG14** (D1), RX **PG9** (D0) | **420000** 8N1, RX pull-up | USART6_RX **DMA2 Stream 1**, USART6_TX **DMA2 Stream 6** |
| Motors 1-4 (DShot600) | TIM1, clock source internal, CH1-CH4 PWM Generation | PE9, PE11, PE13, PE14 | Prescaler 0, counter period **359** (216 MHz / 600 kHz = 360) | **TIM1_UP DMA2 Stream 5**, memory → peripheral, half word |
| LEDs | GPIO_Output | LD1 PB0 (green), **LD2 PB7 (blue)**, LD3 PB14 (red) | Low, speed Low | |
| embassy time driver | TIM12 | (no pins) | Clock source internal, just to reserve it | |

The F7 has **no DMAMUX**: each request only exists on one or two fixed streams, so in the DMA tab pick exactly the streams above. They are the ones the Rust board crate uses, and the compiler rejects any stream that can't serve a request.

### Reserved for later (configure the mode so the pins are claimed; no DMA yet)
| Function | Peripheral | Pins |
|---|---|---|
| Motors 5-8 | TIM8 CH1-CH4 PWM | PC6, PC7, PC8, PC9 |
| Ground station radio | UART4 | TX PD1, RX PD0 |
| VTX OSD | UART7 | TX PE8, RX PE7 |
| ESC telemetry | UART5 | TX PC12, RX PD2 |
| Battery voltage / current | ADC1 IN3 / IN10 | PA3 / PC0 |
| USB | **USB_OTG_FS**, Device Only (was USB_OTG_HS in FS mode on the H723) | PA11 / PA12 |
| Spare bus | SPI4, Full-Duplex Master | SCK PE2, MISO PE5, MOSI PE6 |

Free DMA streams left: DMA1 S2 and S4 (UART4 RX/TX fit these exactly), DMA2 S2, S4 and S7.

### NVIC priorities (pre-emption)
| Priority | Vector |
|---|---|
| 1 | EXTI line[15:10] (IMU INT1, GPS PPS) |
| 2 | every DMA stream in use |
| 3 | TIM8 break and TIM12 global (time driver) |
| 5 | HDMI-CEC global (borrowed vector for the IMU executor) |
| 7 | USART2, USART3, USART6, I2C1 event, I2C1 error |

## 6. Do not enable
- **ETH**. Its RMII pins (PA1, PA2, PA7, PC1, PC4, PC5, PG11, PG13, PB13) stay unassigned.
- USART1 on PB6/PB7 (PB7 is LD2 on this board).
- Anything on PA9/PA10 (USB VBUS/ID), PG6/PG7 (USB power switch / overcurrent), PC13 (user button), PB3 (SWO).

## 7. Project manager
- Project name `FlightController`, location `hw/nucleo-f767zi/`.
- Don't generate code; save the `.ioc` only.
