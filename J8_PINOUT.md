# Waveshare ESP32-S3-Touch-LCD-3.5: J8 header (2×16, 2.54 mm)

The pin-to-GPIO mapping comes from Waveshare's schematic (ESP32-S3-Touch-LCD-3.5-Schematic.pdf, net list for J8). The "SPOTTER use" column follows the `PIN MAP` block and `#define`s in `src/main.cpp`. `WIRING.txt` and `module_wiring.svg` are older and do NOT match: ignore them.

Odd pins are on one row and even pins on the other.

| Pin | Net | SPOTTER use | Notes |
|----:|-----|-------------|-------|
| 1  | VBAT | — | battery connector: **never use** |
| 2  | VBUS (5 V) | module cable 1: 5 V in | |
| 3  | GND | | |
| 4  | GND | | |
| 5  | IO21 | reserved: keyless unlock | camera D7 |
| 6  | USB D− | — | no |
| 7  | IO38 | module cable 4: DAC SDA | own I2C bus, 100 kHz |
| 8  | USB D+ | — | no |
| 9  | IO39 | module cable 5: DAC SCL | |
| 10 | IO11 | — | SD card clock: taken |
| 11 | IO40 | module cable 9: relay enable | HIGH = DAC drives the controller |
| 12 | IO10 | — | SD card MOSI: taken |
| 13 | IO41 | frame sensor TX (its SDA pin) | |
| 14 | IO9  | — | SD card MISO: taken |
| 15 | IO42 | frame sensor RX (its SCL pin) | SH-2 mode only |
| 16 | IO17 | **free** | can read analog (ADC2) |
| 17 | IO45 | — | strapping pin: **never use** |
| 18 | IO18 | module cable 6: throttle sense | ADC2, after the divider |
| 19 | IO46 | — | strapping pin: **never use** |
| 20 | IO0  | — | BOOT button |
| 21 | IO47 | **free** | runs off the flash supply (3.3 V on this board) |
| 22 | ESP_EN | — | reset: no |
| 23 | IO48 | **free** | runs off the flash supply (3.3 V on this board) |
| 24 | PWRON | — | power key: no |
| 25 | ESP_TXD (IO43) | module cable 8: FarDriver RX | |
| 26 | IO7  | — | board I2C (touch, IMU, RTC, codec): **never use** |
| 27 | ESP_RXD (IO44) | module cable 7: FarDriver TX | |
| 28 | IO8  | — | board I2C: **never use** |
| 29 | GND | module cable 2 + frame sensor GND | |
| 30 | GND | | |
| 31 | 3V3 | module cable 3 (3.3 V reference) + frame sensor VCC | |
| 32 | 3V3 | | |

Free GPIOs: **IO17 (pin 16), IO47 (pin 21), IO48 (pin 23)**. IO21 (pin 5) is spare but reserved for keyless unlock.

Never plug in the camera ribbon: it shares IO17/18/21/38–48 with this header.

## Frame sensor (purple BNO08X board, SH-2 mode)

| Sensor pin | Connect to |
|---|---|
| VCC | J8 pin 31 (3.3 V only: the board has no regulator) |
| GND | J8 pin 29 |
| SDA (sensor TX) | J8 pin 13 (IO41) |
| SCL (sensor RX) | J8 pin 15 (IO42) |
| PS0 | GND |
| PS1 | VCC |
| RST, INT, CS, AD0, BOOT | not connected |

For the old RVC mode, swap PS0 and PS1 (PS0 to VCC, PS1 to GND); the SCL wire is then unused.
