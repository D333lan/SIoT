# ESP32 LoRa Pointer

A pocket "find my friend" compass. Two identical devices broadcast their GPS position to each other over
LoRa, and each one shows an arrow on a small OLED pointing at the other, with the distance. No phone,
no mobile signal and no internet are needed for the core function.

- **GPS** gives your position.
- **LoRa (SX1276, 868 MHz)** swaps positions between the two devices every ~60 s.
- **GY-271 magnetometer** gives the direction you are facing, even when standing still.
  If the compass is missing or drops out, the heading falls back to GPS course over ground
  (while moving), then to north-up.
- **SSD1306 OLED (128x64)** shows a compass dial, an arrow to the target, distance, GPS state, and link state.
- **BLE (optional)** exposes a Nordic-UART-style service so a phone app can relay positions to and from
  an MQTT broker when you are out of LoRa range.
- **Flash logging** records a CSV journey log to LittleFS, which you can dump over serial.

> Status: hobby project, works on my bench. Treat range, accuracy and legal compliance as things to
> verify yourself. See [Safety and legal](#safety-and-legal).

## Hardware

| Part | Notes |
|------|-------|
| ESP32 board | Pin numbers suggest an ESP32-C3 board. Other ESP32 variants work if you change the pins |
| SX1276 LoRa module | 868 MHz (EU/UK). Use 915 MHz parts and settings for the US |
| GPS module | Any NMEA module at 9600 baud (u-blox NEO-6M/7M/8M style) |
| GY-271 | QMC5883L (0x0D), HMC5883L (0x1E) or QMC5883P (0x2C), auto-detected |
| SSD1306 OLED | 128x64 I2C, address 0x3C or 0x3D |
| Antenna | A proper 868 MHz antenna on the LoRa module. Never transmit without one |

Full pin map and wiring notes: [docs/WIRING.md](docs/WIRING.md).

The MPU6050 is **not used** by this sketch. There is no accelerometer, so there is **no tilt
compensation**: hold the device level for a correct compass heading.

## Software setup

### Arduino IDE

1. Install the ESP32 board package (Espressif) and select your board.
2. Install these libraries from the Library Manager:
   - `TinyGPSPlus` (Mikal Hart)
   - `RadioLib` (Jan Gromeš)
   - `Adafruit GFX Library`
   - `Adafruit SSD1306`
   - `NimBLE-Arduino` (h2zero), **version 2.x** (the sketch uses the 2.x callback signatures). Only needed if `USE_BLE` is 1
3. Open `pointer_gps_mag/pointer_gps_mag.ino` (the folder name must match the file name).
4. On ESP32-C3 boards with native USB, enable **USB CDC On Boot** so Serial works.
5. Upload, then open the Serial Monitor at **115200** baud.

`Preferences` and `LittleFS` ship with the ESP32 core.

### PlatformIO

```
pio run -t upload
pio device monitor
```

`platformio.ini` points at the `pointer_gps_mag` folder and pins the library versions. Adjust the
`board` line to match your hardware.

## First run

1. Open the Serial Monitor. The start-up I2C scan should list the OLED and the compass.
2. Calibrate the compass: send `k`, hold the device **level**, and turn it slowly through two or more
   full circles for 20 s. The result is saved to flash.
3. Wait for a GPS fix (the screen shows `GPS nsat`). Do this outdoors.
4. Set a target. Either send `t 51.507351,-0.127758`, or let the twin device send you its position
   over LoRa, which becomes the target automatically.
5. If the arrow moves the wrong way or is offset, adjust `MAG_REVERSE` and `MAG_MOUNT_OFFSET_DEG`
   (see below).

## Using two devices

Flash the same sketch to both. Both must share the same LoRa settings (frequency, bandwidth, SF, coding
rate, sync word). Each device broadcasts `lat,lon,seq` every 60 s (plus 0-3 s of random jitter) once it
has a fresh GPS fix, and treats any `lat,lon` packet it receives as its new target. Change
`LORA_SYNC_WORD` if you want to keep other LoRa users out of your link.

## Reading the screen

- **Dial** with a fixed triangle at the top (the way the device faces) and an `N` marking true north.
- **Arrow** points at the target relative to your heading. Within 10 m (`NEAR_M`) it becomes a ring.
- **Right-hand column**: `LoRa` / `BT` link dots (filled = active), distance, GPS state, target source
  (`Twin 42s`, `OLD`, `Manual tgt`), and a short message or the last LoRa RSSI.

## Serial commands (115200 baud)

| Command | Action |
|---------|--------|
| `t lat,lon` | Set and save the target, e.g. `t 51.507351,-0.127758` |
| `g` | Set the target to the current position |
| `o lat,lon` | Simulate your own position for indoor testing (`o` alone turns it off) |
| `p` | Print GPS, target, LoRa, BLE and heading status |
| `n` | Toggle forced north-up |
| `l` | Send your position over LoRa immediately |
| `k` | Calibrate the compass (20 s, hold level) |
| `m` | Compass info |
| `r` | Dump the journey log as CSV |
| `c` | Clear the journey log |
| `h` | Help |

## Configuration

Settings are `const` values near the top of the sketch.

| Setting | Default | Meaning |
|---------|---------|---------|
| `USE_BLE` | `1` | Set to 0 to compile without BLE |
| `LORA_FREQ_MHZ` | `868.3` | 868 MHz for UK/EU. 915.0 for the US, check local rules |
| `LORA_SF` / `LORA_BW_KHZ` | `9` / `125` | Higher SF = more range, slower, more airtime |
| `LORA_SYNC_WORD` | `0x12` | Change to isolate your link |
| `LORA_POWER_DBM` | `14` | 25 mW, the usual limit in the 868.0-868.6 MHz sub-band |
| `SEND_OWN_POSITION` | `true` | Broadcast your position. Set to false for receive-only |
| `SEND_INTERVAL_MS` | `60000` | Broadcast interval |
| `MIN_SATS` / `MAX_HDOP` | `4` / `5.0` | Minimum quality for a "good" fix |
| `NEAR_M` | `10` | Distance at which the arrow turns into a ring |
| `MAG_DECLINATION_DEG` | `0.0` | Magnetic to true north correction (east positive). Look up yours |
| `MAG_MOUNT_OFFSET_DEG` | `-90.0` | Rotation if the module's X axis is not the device's "forward" |
| `MAG_REVERSE` | `true` | Flip if heading decreases when you turn clockwise |
| `BLE_SEND_OWN_POSITION` | `true` | Also send your position to the phone |
| `LOG_INTERVAL_MS` | `10000` | Journey log interval |

## Heading logic

1. **Compass** (if found, calibrated and not overridden). Works standing still.
2. **GPS course**, used while moving faster than 1 m/s. The last heading is held for 20 s after you stop.
3. **North-up** otherwise. The arrow then shows the true bearing to the target.

`n` forces north-up, and the simulated position (`o`) is always north-up.

## BLE protocol

The device advertises as `ESP32-Pointer` using the Nordic UART layout:

| Role | UUID |
|------|------|
| Service | `6e400001-b5a3-f393-e0a9-e50e24dcca9e` |
| RX (phone writes to device) | `6e400002-b5a3-f393-e0a9-e50e24dcca9e` |
| TX (device notifies phone) | `6e400003-b5a3-f393-e0a9-e50e24dcca9e` |

- Phone to device: `lat,lon[,seq]` sets the target. `L:lat,lon[,seq]` is a replay of the last-known twin
  position from the broker. It is used only until the first live twin packet arrives after boot, so an
  old value can never overwrite live data.
- Device to phone: `lat,lon,seq`, every 120 s when the phone is subscribed (if `BLE_SEND_OWN_POSITION`).

The phone-side relay app is not part of this repository.

## Journey log

Every 10 s while there is a fresh GPS fix, a row is appended to `/journey.csv` on LittleFS:

```
uptime_s,my_lat,my_lon,partner_lat,partner_lon,heading_deg,bearing_to_partner_deg,rssi,snr,twin_seq,twin_via
```

`twin_via` is `LoRa`, `BLE`, `BLE-old`, `manual` or `none`. Send `r` to print the file between
`--- BEGIN CSV ---` and `--- END CSV ---` markers, and `c` to clear it. If the header format changes
between versions, the old file is kept as `/journey_old.csv`.

## Troubleshooting

- **"Compass lost, retrying"**: a flaky I2C bus. Check wiring and pull-ups, shorten the leads, and
  keep the LoRa antenna away from the I2C wires. The sketch includes an I2C watchdog that logs when the
  OLED stops answering and whether LoRa was transmitting at that moment. If dropouts line up with
  transmits, suspect power sag (add a bulk capacitor or use a better supply) or RF pickup.
- **`LoRa init FAILED, code ...`**: check the SPI wiring, NSS/RST/DIO0 pins and that the module has a
  stable 3.3 V supply.
- **Arrow turns the wrong way**: toggle `MAG_REVERSE`.
- **Arrow offset by a constant angle**: change `MAG_MOUNT_OFFSET_DEG`.
- **Heading wobbles or is wrong indoors**: calibrate again, away from metal and magnets, and keep the
  device level.
- **No GPS fix**: go outdoors and give a cold start a few minutes. Check that `GPS_RX_PIN` is wired
  to the GPS module's TX.

## Safety and legal

- **Your position is broadcast unencrypted** over LoRa to anyone listening on the same settings.
  Do not use this where that matters, or set `SEND_OWN_POSITION = false` on a device that should only receive.
- **Radio rules differ by country.** The defaults suit the UK/EU 868.0-868.6 MHz sub-band (25 mW, duty
  cycle limits). Check your local regulations before changing frequency or power.
- This is not a safety or navigation device. Do not rely on it in situations where being wrong could
  hurt someone.

## License

MIT. See [LICENSE](LICENSE).
