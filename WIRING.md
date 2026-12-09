# Wiring

Pin numbers come from the `#define`s in `pointer_gps_mag.ino`. All parts run from **3.3 V**.

## Pin map

| Function | ESP32 pin | Connects to |
|----------|-----------|-------------|
| I2C SDA | GPIO 8 | OLED SDA, GY-271 SDA |
| I2C SCL | GPIO 9 | OLED SCL, GY-271 SCL |
| LoRa SCK | GPIO 4 | SX1276 SCK |
| LoRa MISO | GPIO 5 | SX1276 MISO |
| LoRa MOSI | GPIO 6 | SX1276 MOSI |
| LoRa NSS (CS) | GPIO 2 | SX1276 NSS |
| LoRa DIO0 | GPIO 1 | SX1276 DIO0 (RX done / TX done interrupt) |
| LoRa RST | GPIO 0 | SX1276 RESET |
| GPS RX | GPIO 20 | GPS **TX** |
| GPS TX | GPIO 21 | GPS **RX** |

GPS baud rate is 9600.

## I2C devices

| Device | Address |
|--------|---------|
| SSD1306 OLED | 0x3C (or 0x3D) |
| QMC5883L | 0x0D |
| HMC5883L | 0x1E |
| QMC5883P | 0x2C |

The bus runs at 100 kHz normally, and at 400 kHz only while the OLED is being refreshed.
The MPU6050 (0x68) is not used. If one is fitted to the GY-271 breakout it is never addressed, but
it is still on the bus. Disconnect it when chasing I2C problems.

## Block diagram

```
                +-----------------+
 GPS TX  ------>| GPIO20 (RX)     |
 GPS RX  <------| GPIO21 (TX)     |
                |                 |        +-----------+
 OLED SDA ------| GPIO8  (SDA)    |        | SX1276    |
 GY-271 SDA ----|                 |--SPI-->| SCK  GPIO4|
 OLED SCL ------| GPIO9  (SCL)    |        | MISO GPIO5|
 GY-271 SCL ----|                 |        | MOSI GPIO6|
                |    ESP32        |        | NSS  GPIO2|
                |                 |        | DIO0 GPIO1|
                |                 |        | RST  GPIO0|
                +-----------------+        +-----------+
```

## Tips

- **Antenna first.** Never power up the SX1276 transmitting without an antenna attached.
- **Power.** A LoRa transmit draws a burst of current. A weak 3.3 V rail can sag and upset the I2C
  devices. Add a 100 uF or larger capacitor near the LoRa module if you see dropouts that line up with
  transmissions.
- **I2C pull-ups.** Most breakout boards already carry pull-ups. Several boards on one bus can end up
  with pull-ups that are too strong in parallel. If the bus is unreliable, try removing some.
- **Compass placement.** Keep the GY-271 away from the battery, motors, speakers and the LoRa/GPS
  boards' metal shields. Mount it level, with the X axis pointing the same way as the device's forward
  direction, or set `MAG_MOUNT_OFFSET_DEG` to compensate.
- **ESP32-C3 USB.** GPIO 18/19 are the native USB pins. The sketch avoids them. GPIO 20/21 are normally
  UART0, but the sketch uses them with a separate `HardwareSerial(1)` for the GPS.
- **Strapping pins.** On the ESP32-C3, GPIO 2, 8 and 9 are strapping pins. If the board fails to boot
  or enter the bootloader with parts attached, disconnect those wires and try again.
