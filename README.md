# scout-robot

Code running on the lab's AgileX Scout 2.0 (Jetson AGX, Ubuntu 20.04, ROS 2 Foxy).
Perception is camera-only: RealSense D435i depth turned into a virtual 2D `/scan`.

## Layout

| Path | What |
|------|------|
| `scripts/` | Test and driving scripts, run from `~` on the robot as `python3 <script>.py` |
| `system/systemd/` | Boot units: `scout-base` (CAN base driver), `realsense`, `depth-scan`; tailscaled clock-wait drop-in |
| `system/udev/80-scout-can.rules` | Brings `can0` up at 500k when the USB-CAN adapter appears |
| `patches/scout_ros2-foxy.patch` | One-line Foxy build fix to `agilexrobotics/scout_ros2` |

## Stack on the robot

- `~/ros2_ws/src`: `agilexrobotics/scout_ros2` (+ patch), `westonrobot/ugv_sdk`, `ros-drivers/velodyne` (unused).
- Topics: `/cmd_vel`, `/odom`, `/scout_status`, `/tf` (50 Hz); `/scan` from depth (12 Hz, 640 beams, ±40°, 0.3–6 m).
- RC switch SWB up = command mode. Stop the base: `sudo systemctl stop scout-base`.

## Scripts

- `hall_lib.py`: shared helpers (ROS I/O, gyro heading, front e-stop).
- `hall_test.py`, `hall_test2.py`: straight + 180° turn; v2 holds heading on the camera gyro (wheel odom under-reads rotation ~7%).
- `turn180.py`, `fig8.py`: turn and figure-eight tests.
- `obstacle_test.py`: drive until something is within 1 m, stop.
- `single.py` / `run_single.py`: single-obstacle sidestep (clean real run: 4 m, 0 e-stops).
- `lap.py` / `run_lap.py`: full lab-loop circuit, camera-only (pure pursuit + wall compass), ported from the MuJoCo twin.
- `rs_check.py`: RealSense stream sanity check.

## Install the system files

```bash
sudo cp system/systemd/*.service /etc/systemd/system/
sudo mkdir -p /etc/systemd/system/tailscaled.service.d && sudo cp system/systemd/tailscaled.service.d/*.conf /etc/systemd/system/tailscaled.service.d/
sudo cp system/udev/*.rules /etc/udev/rules.d/ && sudo udevadm control --reload
sudo systemctl daemon-reload && sudo systemctl enable --now scout-base realsense depth-scan
```

Gotchas: no RTC battery (boots at 1999, hence the tailscaled drop-in); MAXN power mode browned out the USB hub, stay on 15 W (`nvpmodel -m 7`).
