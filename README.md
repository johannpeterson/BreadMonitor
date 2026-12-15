# Bread Monitor

An ESP32-S3 temperature and humidity monitor for a bread proofing box, with
optional control of a 12 V heater. It serves a web page on your local network
showing live readings, 24-hour graphs and the heater controls.

> **This project switches a heater.** Read [Safety](#safety) before connecting one.

## Parts

- ESP32-S3 development board
- AM2315C temperature/humidity sensor (an AHT20 in a housing, I2C address 0x38)
- 10 µF capacitor for the sensor supply (recommended)

For the heater:

- 12 V DC supply and 12 V heating element
- Buck converter, 12 V to 5 V (LM2596 or MP1584)
- IRLB8721 N-channel MOSFET
- Resistors: 220 Ω, 10 kΩ, 2.2 kΩ (¼ W)
- 1N5819 diode and an LED
- Fuse and holder, rated about 1.25 × the heater current
- Thermal fuse or thermostat, rated for the heater and the box (see [Safety](#safety))

## Wiring

### Sensor

| AM2315C wire | ESP32-S3 |
|---|---|
| Red (VDD) | 3V3 |
| Black (GND) | GND |
| Yellow (SDA) | GPIO 8 |
| White (SCL) | GPIO 9 |

Use 3V3, **not 5V**: the sensor's built-in pull-ups connect SDA and SCL to its
supply voltage. No external pull-ups are needed. Put the 10 µF capacitor across
VDD and GND, close to the sensor.

### Heater

![Heater driver schematic](heater-driver.svg)

- **Gate:** GPIO 4 → 220 Ω → MOSFET gate, with 10 kΩ from gate to GND. The
  pull-down keeps the heater off while the ESP32 boots.
- **Heater:** between fused +12 V and the MOSFET drain. Source goes to GND.
- **Diode:** across the heater, stripe (cathode) to +12 V.
- **Indicator:** 2.2 kΩ and the LED in series, across the heater. Lit means the heater is on.
- **Ground:** the supply, buck converter and ESP32 share a common ground.
- **MOSFET pins:** G, D, S from left to right, seen from the front with the legs down.

Set the buck converter to 5.0 V **before** connecting the ESP32, and unplug the
converter before connecting USB. Use heavy wire for the paths that carry heater
current (the thick lines in the schematic).

The schematic doesn't show the thermal fuse. Wire it in series with the heater.

The breadboard layout is in [circuit.pdf](circuit.pdf) and [circuit.fzz](circuit.fzz) (Fritzing).

## Software setup

1. In the Arduino IDE, install the **esp32** boards package by Espressif,
   version 3.0 or later.
2. In Library Manager, install **Adafruit AHTX0** and its dependencies.
3. Create your `secrets.h` in the sketch folder:

   ```sh
   cp secrets.h.example secrets.h
   ```

   Then fill in your own values:

   ```cpp
   #define WIFI_SSID     "your-ssid"
   #define WIFI_PASSWORD "your-password"
   #define PAGE_TITLE    "Bread Monitor"
   ```

   `secrets.h` is listed in `.gitignore`. Keep it out of version control. The
   password is also compiled into the firmware, so don't share built binaries.
4. Select your ESP32-S3 board and upload the sketch.
5. Open <http://bread.local/>. If that doesn't resolve, use the IP address
   printed on the serial monitor (115200 baud).

The ESP32 only supports 2.4 GHz WiFi.

## Using it

The target can be set from 15 to 40 °C (default 27 °C). There are two heater modes:

- **On/off:** a thermostat that switches 0.25 °C either side of the target.
- **PID:** varies the average power by switching the heater on for part of each
  period (0.1 to 100 s, default 10 s). Gains, period and maximum power are under
  "PID tuning" on the page.

To tune the PID, set Ki and Kd to 0 and raise Kp until the temperature just
starts to oscillate, then halve it. Add Ki until it settles on the target. Kd is
rarely needed.

Heater settings are saved in flash. The graphs are kept in RAM and start empty
after each reset.

### HTTP endpoints

| Endpoint | Purpose |
|---|---|
| `GET /data` | Latest reading and heater status, as JSON |
| `GET /history` | Up to 24 h of one-minute averages, as JSON |
| `POST /heater` | Change settings: `enabled`, `target` (°C), `mode` (`onoff` or `pid`), `kp`, `ki`, `kd`, `period` (s), `maxpwr` (%) |

```sh
curl -d enabled=1 -d target=26 http://bread.local/heater
```

## Safety

**The software limits are not enough on their own.** Fit a thermal fuse or
thermostat in series with the heater, as well as the current fuse. A MOSFET can
fail switched on, and then nothing in the software can turn the heater off.

The sketch turns the heater off when:

| Condition | Result |
|---|---|
| No good sensor reading for 10 s | Off until readings return |
| Heater control code hasn't run for 10 s (program stalled) | Off until it runs again |
| Temperature reaches 45 °C | Locked off until re-enabled on the web page |
| An hour at full power without warming by 1 °C | Locked off until re-enabled on the web page |

In PID mode, "full power" means at least 95% of the maximum power setting.

Know these limits too:

- **Heating resumes by itself.** If heater control was on, it starts again after
  a reset or power cut, once WiFi connects.
- **There is no login.** Anyone on your network can change the heater settings.
  Don't expose the device to the internet.
- **The temperature is measured only at the sensor.** The element and anything
  touching it can be much hotter. Keep flammable material away from it, and keep
  the sensor inside the box.

Test with someone watching before leaving it running, including unplugging the
sensor to confirm that the heater turns off.

## License

Released into the public domain under [CC0 1.0](LICENSE).
