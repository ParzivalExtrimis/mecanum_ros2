#!/bin/bash
# The container's default command: wait for the robot's USB devices, then start the base
# (mecanum_bringup hardware.launch.py; extra arguments pass through to it).
#
# At power-up Docker can start this before the USB hub has enumerated and before the udev
# helper has asked each ESP32 for its HELLO (jetson/udev), so the /dev/mecanum_* names may not
# exist yet. The drive's hardware plugin fails for good if its port is missing at start, while
# the sensor hubs and the C1 driver retry by themselves, so only the drive is waited for until
# it appears; the others for at most WAIT_OTHERS seconds, then the base starts without them
# (their topics stay silent and the safety gate blocks for them).
set -u
WAIT_OTHERS=${WAIT_OTHERS:-30}
missing=""

until [ -e /dev/mecanum_drive ]; do
    echo "start_base: waiting for /dev/mecanum_drive (the drive board: plugged in, powered?)"
    sleep 2
done
for second in $(seq "$WAIT_OTHERS"); do
    missing=""
    for name in front rear lidar_2d; do
        [ -e "/dev/mecanum_$name" ] || missing="$missing /dev/mecanum_$name"
    done
    [ -z "$missing" ] && break
    [ $((second % 5)) -eq 1 ] && echo "start_base: waiting for$missing"
    sleep 1
done
[ -n "$missing" ] && echo "start_base: starting without$missing (still missing after ${WAIT_OTHERS} s)"
exec ros2 launch mecanum_bringup hardware.launch.py "$@"
