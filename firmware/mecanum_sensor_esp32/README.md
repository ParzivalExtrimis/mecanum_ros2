# mecanum_sensor_esp32: front and rear sensor board firmware

One sketch, `mecanum_sensor_esp32.ino`, for the two sensor boards (classic ESP32 DevKit). Each
board reads the two ultrasonics and two cliff ToF sensors on its end of the robot and streams
the ranges to the Jetson over USB serial. The host side is the `sensor_hub` node (planned in
`mecanum_sensors`); until then, `tools/sensor_board_check.py` reads a board without ROS.

The robot has **no bumpers**, and the **e-stop cuts the power supply** (a press is a total
power loss, the Jetson included). So the board has no switch inputs.

**Front board flashed 2026-11-16** (firmware 1.0, role front, port
`/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_9e7a315acf71f0118698029f1045c30f-if00-port0`).
All four sensors stream: ultrasonics about 10 Hz, cliffs about 20 Hz, frames 20 Hz, no errors.
**Rear board flashed 2026-11-16** (role rear). It is a CH340 board, like the drive, with the
same wiring (probed). Both boards stream cleanly. The three boards are told apart by their
HELLO, not by USB: see `jetson/udev/README.md` (`/dev/mecanum_front`, `/dev/mecanum_rear`,
`/dev/mecanum_drive`).

## 1. Install

1. **Board package:** Arduino-ESP32 core 3.x (built against 3.3.12).
2. **Library:** **VL53L0X by Pololu** (1.3.1), from the Library Manager. The fitted cliff
   modules are **VL53L0X** (they answer 0xEE at register 0xC0), not the BOM's VL53L1X.

## 2. Board options

| Option | Value |
|---|---|
| Board | ESP32 Dev Module (`esp32:esp32:esp32`) |
| Core Debug Level | None (log output would share the host's serial line) |
| Upload speed | 921600 |
| Everything else | Defaults |

## 3. Wiring and CONFIG

The pins were found on the **front** board with a listen-only wiring probe on 2026-11-16:

| Signal | GPIO | Notes |
|---|---|---|
| Ultrasonic left TX → ESP32 RX | 18 | `PIN_US_LEFT_RX` |
| Ultrasonic right TX → ESP32 RX | 25 | `PIN_US_RIGHT_RX` |
| Ultrasonic RX lines | not used | The sensors free-run (RX floating/high). The probe could not tell where they go. |
| I2C SDA / SCL | 21 / 22 | external pull-ups present |
| Cliff left XSHUT | front 33, rear 32 | `PIN_XSHUT_LEFT`, set to address 0x30 at boot |
| Cliff right XSHUT | front 32, rear 33 | `PIN_XSHUT_RIGHT`, set to address 0x31 at boot |

**Left and right verified on the front board by the owner's cover test (2026-11-16).** The
ultrasonics were right as probed; the cliff XSHUT pins were swapped and are now 33 (left) and
32 (right). "Left" means the robot's +y side, for the rear board too: `rear_left` is the rear
sensor on the robot's left. Repeat the cover test on the rear board (section 5); if a pair is
swapped, swap its two pin numbers and re-upload.

`ROLE` is `ROLE_FRONT` by default. The rear board is built with `-DROLE=1` (section 4), so the
source never needs editing. The rear board's wiring was probed on 2026-11-16 and matches the
front's, except that its cliff pair is the other way round (owner's cover test). The XSHUT pins
therefore follow `ROLE`.

## 4. Upload

```bash
cd firmware/mecanum_sensor_esp32
arduino-cli compile --fqbn esp32:esp32:esp32:DebugLevel=none --build-path build .
arduino-cli upload  --fqbn esp32:esp32:esp32:DebugLevel=none,UploadSpeed=921600 \
    --build-path build -p /dev/ttyUSB0 .

# rear board: the same, with the role set at build time
arduino-cli compile --fqbn esp32:esp32:esp32:DebugLevel=none \
    --build-property "compiler.cpp.extra_flags=-DROLE=1" --build-path build_rear .
arduino-cli upload  --fqbn esp32:esp32:esp32:DebugLevel=none,UploadSpeed=921600 \
    --build-path build_rear -p /dev/ttyUSB0 .
```

Check the role after an upload: `tools/sensor_board_check.py` prints it in the HELLO line.

## 5. Bench check

```bash
python3 tools/sensor_board_check.py --port /dev/ttyUSB0
```

Expected: a HELLO line with the right role, then once a second the four ranges with status
`ok`, ultrasonics about 10 Hz, cliffs about 20 Hz, frames about 20 Hz, `bad 0`, and `i2c 0`.

- **Cover test:** a hand 10 cm in front of the robot's left ultrasonic must change `us_left`.
  A finger under the left cliff sensor must change `cliff_left`.
- **Drop:** lift that corner, or hold the board over a table edge. The cliff reading rises
  above about 0.17 m or turns `no target`.
- **Unplug a cliff sensor:** its status turns `FAULT`, `i2c` counts up, and it recovers within
  about a second when plugged back in.

## 6. Protocol (version 1)

**Framing** is as the drive board's (`docs/hardware_drive_test.md`, section 1): a frame is
`COBS(type, body, crc) 0x00`, with CRC-16/CCITT-FALSE over type and body sent little-endian.
All fields are little-endian, packed. The serial link runs at 921600 baud. The message codes
differ from the drive's, so the drive plugin can never accept a sensor board.

| Code | Name | Direction | Body (bytes) | When |
|---|---|---|---|---|
| 0x41 | HELLO | board → host | 7 | At boot, every 1 s, and in answer to HELLO_REQ |
| 0x42 | HELLO_REQ | host → board | 0 | Any time |
| 0x50 | RANGES | board → host | 30 | Every 50 ms (20 Hz) |

**HELLO:** u16 protocol version (1), u8 firmware major, u8 firmware minor, u8 role
(0 front, 1 rear), u8 ultrasonics (2), u8 cliffs (2).

**RANGES:**

| Offset | Type | Field |
|---|---|---|
| 0 | u32 | sequence number |
| 4 | u32 | board millis |
| 8 | 4 × {u16 mm, u8 status, u8 count} | ultrasonic left, ultrasonic right, cliff left, cliff right |
| 24 | u16 | ultrasonic checksum errors |
| 26 | u16 | I2C errors (cliff sensor timeouts and re-inits) |
| 28 | u16 | host frames rejected |

- `count` goes up by one for every new measurement and wraps at 256. The host publishes a
  sensor only when its count changes, so each topic runs at the sensor's own rate.
- `status`:
  - 0 `ok`;
  - 1 `no target`: an ultrasonic value outside 30 to 4500 mm, or a cliff reading that is not
    a valid range. The host publishes +inf, and for a cliff sensor the safety gate reads +inf
    as a drop;
  - 2 `stale`: no new measurement for 300 ms (ultrasonic) or 150 ms (cliff);
  - 3 `fault`: the cliff sensor failed to start or stopped answering. It is re-initialised
    every second.
- The host does not publish a stale or faulted sensor. The safety gate's lost-sensor timeouts
  then stop the robot, so no extra safety logic is needed on either side.
