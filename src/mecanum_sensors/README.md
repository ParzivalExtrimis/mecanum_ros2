# mecanum_sensors

The host side of the robot's two sensor boards (`firmware/mecanum_sensor_esp32`). Each board
reads two ultrasonics and two cliff ToF sensors. The robot has no bumpers and no camera.

| Node | Publishes | Frame |
|---|---|---|
| `sensor_hub` (`role:=front`, `port:=/dev/mecanum_front`) | `/ultrasonic/front_{left,right}`, `/cliff/front_{left,right}` (`sensor_msgs/Range`) | `ultrasonic_<pos>_link`, `cliff_tof_<pos>_link` |
| `sensor_hub` (`role:=rear`, `port:=/dev/mecanum_rear`) | `/ultrasonic/rear_{left,right}`, `/cliff/rear_{left,right}` | as above |

- One message per new measurement: about 10 Hz from the ultrasonics and 20 Hz from the cliff
  sensors, stamped on receipt.
- "No target" is published as +inf. The safety gate reads +inf from a cliff sensor as a drop.
- A stale or faulted sensor is not published. The gate's lost-sensor watchdogs then stop the
  robot; this node has no safety logic of its own.
- The board must answer HELLO with the expected role before anything is published, so swapped
  cables fail loudly.
- A failed or silent port is reopened every second, so the node survives a USB hub reset.

The stable port names come from `jetson/udev/`. Protocol: the firmware README, section
"Protocol".

```bash
ros2 run mecanum_sensors sensor_hub --ros-args -p role:=front -p port:=/dev/mecanum_front
# without hardware:
ros2 run mecanum_sensors fake_sensor_board --link /tmp/fake_front --role front
```

`tools/sensor_board_check.py` reads a board without ROS, for the bench.
