# home-thermostat-ESP32-OLED-DS1820-WiFi-NTP
A weekly thermostat based on the **ESP32**, featuring a **DS18B20** temperature sensor, a * SSD1306 OLED (128×64)** display, a relay output, a 4-button menu, schedule storage in **EEPROM** (with CRC-16), and a hardware switch for "AWAY" mode (16 °C).


## Key Features
- **7-day schedule:** 6 independent intervals for each day of the week (including overnight periods spanning midnight); range `10.0–30.0 °C` with `0.1 °C` increments.
- **Control with `±0.5 °C` hysteresis** and a safety relay shut-off in the event of a fault or disconnection of the DS18B20 sensor.
- **AWAY mode (16 °C temperature maintenance):** A toggle switch on `GPIO27` (connected to `GND`) overrides the weekly schedule, setting the temperature to `16.0 °C` and displaying an `AWAY / TEMP 16` indicator on the OLED.
- **NTP time + automatic daylight saving time** (`CET-1CEST`; synchronization every 24 hours, followed by Wi-Fi deactivation).
- **OLED interface:** Uses `FreeSansBold` rounded fonts from the `Adafruit_GFX` library, features 40 ms non-blocking button debouncing, and includes auto-repeat functionality for the `+`/`−` buttons.

## Pinout (excluding strapping pins)
| Peripheral | ESP32 GPIO | Note |
|---|---|---|
| OLED SSD1306 (`0x3C`) | `GPIO21` (SDA), `GPIO22` (SCL) | I²C 100 kHz |
| DS18B20 Thermometer | `GPIO4` | 1-Wire, external `4.7 kΩ` pull-up to `3.3 V` |
| Heating Relay | `GPIO23` | Active `HIGH` |
| `SET` Button | `GPIO25` | To `GND`, internal `INPUT_PULLUP` |
| `+` Button | `GPIO13` | To `GND`, internal `INPUT_PULLUP` |
| `−` Button | `GPIO14` | To `GND`, internal `INPUT_PULLUP` |
| `ENTER` Button | `GPIO26` | To `GND`, internal `INPUT_PULLUP` |
| `AWAY 16 °C` Switch | `GPIO27` | To `GND`, internal `INPUT_PULLUP` (`LOW` = active) |

## Nastavenie pred nahraním
Skopírujte súbor `secrets.example.h` na `secrets.h` a do `secrets.h` zadajte názov a heslo svojej Wi-Fi siete (`WIFI_SSID`, `WIFI_PASSWORD`). Až potom otvorte `termostat_esp32_fixed.ino` v Arduino IDE a skompilujte program. Súbor `secrets.h` ostáva len lokálne a do repozitára sa neukladá.

Potrebné knižnice: `Adafruit SSD1306`, `Adafruit GFX`, `OneWire`, `DallasTemperature`.
