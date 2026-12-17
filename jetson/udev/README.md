# Stable names for the three ESP32 boards

On the Jetson, all three boards are plugged in at once. Two of them, the drive board and the
rear sensor board, use a CH340 USB bridge with no serial number, so `/dev/serial/by-id` gives
them the same name, and `/dev/ttyUSB*` numbers depend on the plug-in order. These files ask
each board who it is when it is plugged in, and name it:

| Link | Board | USB bridge | Answers with |
|---|---|---|---|
| `/dev/mecanum_drive` | drive | CH340 (1a86:7523) | drive HELLO (0x01) |
| `/dev/mecanum_front` | front sensor board | CP2102N (10c4:ea60) | sensor HELLO (0x41), role 0 |
| `/dev/mecanum_rear` | rear sensor board | CH340 (1a86:7523) | sensor HELLO (0x41), role 1 |
| `/dev/mecanum_lidar_2d` | RPLIDAR C1 | CP2102N (10c4:ea60), serial `50144db5dd31f1119787935f30d20014` | not asked: named by its serial number |
| `/dev/mecanum_l2` | Unitree L2 over USB | CDC-ACM (`ttyACM*`) | not asked: the only ACM device |

**No name clash (checked 2026-11-16).** Kernel names (`ttyUSB0..3`, `ttyACM0`) follow the
plug-in order and are never used. `/dev/serial/by-id` names clash only for the drive and rear
boards (both CH340, no serial number), and the HELLO settles those two. The front board and the
C1 share a chip type but answer differently (HELLO or silence) and have distinct serial
numbers. The L2 is the only ACM device. There is no camera.

**Verified on the laptop (2026-11-16)** with the hub's devices connected:
- `ttyUSB1` answered `front`, and `ttyUSB2` (CH340) answered `rear`;
- the C1 (`ttyUSB0`) stayed silent and is now pinned by its serial number;
- the drive board answered `drive` earlier, but only on the fake drive board, not the real one.

**To do:** pin the L2 by its serial number when it is attached.

## Install (on the Jetson host, not in the container)

1. Remove `brltty`. On Ubuntu 22.04 it claims every CH340 and the port vanishes:
   `sudo apt remove brltty`.
2. Copy the files:
   ```bash
   sudo install -D -m 755 mecanum_esp32_id.py /usr/local/lib/mecanum/mecanum_esp32_id.py
   sudo install -m 644 99-mecanum-esp32.rules /etc/udev/rules.d/
   sudo udevadm control --reload
   ```
3. Unplug and replug each board, or reboot.

## Check

```bash
ls -l /dev/mecanum_*              # three links, to three different ttyUSB devices
python3 mecanum_esp32_id.py --list   # only while ROS is stopped: it can reset the boards
```

- If a link is missing, the board did not answer within 2.5 s. Possible causes: wrong
  firmware, a port held by another program, or `brltty`. Replug it, then check with `--list`.
- `sudo udevadm trigger` must leave the links in place. The board's name is kept from the
  "add" event, and the board is not asked again.
- The container sees the links through its `/dev` bind mount.
