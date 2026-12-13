# jetson/ — the robot's computer (Jetson Orin Nano Super)

The Jetson will ride on the robot: vision (stereo camera, lidar), later speech and the chest touch screen. It doesn't
talk CAN (the builder's call: the motors stay on the Pi side). `ssh jetson`; JetPack 7.2.1 / Ubuntu 24.04, running from the
256 GB microSD (the 64 GB card is a boot-ready spare). Setup notes: Robot Lab, plan step 43.

| File | What |
|---|---|
| `setup/setup_jetson.sh` | the Jetson's setup, safe to re-run: `rsync -a ~/humanoid/jetson/setup/ jetson:~/jetson/ && ssh jetson 'sudo bash ~/jetson/setup_jetson.sh'` |
| `setup/ch341/` | the CH341 USB-serial driver built with DKMS |
| `setup/build_custom_iso.sh`, `locate_in_iso.py` | a copy of NVIDIA's installer ISO that leaves room on the card |
| `setup/vhdx2raw.py`, `partition_sd.sh` | cloning the card onto a bigger one (Rufus VHDX -> .img -> Rufus DD, then grow the partitions; dry run by default) |
| `lidar_probe.py`, `lidar_test.py` | the 2D lidar (below) |

The stereo camera's files are in `vision/`.

## What is installed, and Layer 3 (checked 2026-12-12)

CUDA toolkit 13.2, TensorRT 11.4 (`libnvinfer`), OpenCV 4.8 (`cv2` works in system Python); 7.3 GB RAM, 54 GB free on
the system partition. **Not installed:** ROS 2, Isaac ROS, PyTorch; `docker` is not usable. Navigation and perception
(mapping, Nav2, depth, a detector, local voice commands) are planned in `docs/LAYER3_PLAN.md`, to be proven on a
wheeled rover first; installing ROS 2 Jazzy here is that plan's P1 and needs the builder's go.

Added on 2026-12-13: Arduino CLI 1.6.0 and the `arduino:avr` core, installed in the user's home folder at
`~/.local/bin/arduino-cli`. They are for flashing the rover's Mega, which is on `/dev/ttyACM0`; the lidar is on
`/dev/ttyUSB0`. Steps: `../rover/bench/README.md`.

## Lidar

- `lidar_probe.py`: finds which lidar is on a serial port (listens for streaming lidars at common bauds, asks Slamtec /
  YDLIDAR for their info; stops the motor at the end).
- `lidar_test.py [seconds] [port] [out.csv]`: RPLIDAR C1 bench test: info, health, a standard scan (it spins), per-turn
  stats, the last 5 turns as CSV. Stops the scan + motor at the end.

Copy and run: `scp jetson/lidar_test.py jetson:/tmp/ && ssh jetson python3 /tmp/lidar_test.py 10`.

**2026-12-07, first test:** Slamtec RPLIDAR C1 (model 0x41, firmware 1.02, hardware 18) on a CP2102N at
`/dev/ttyUSB0` (`/dev/serial/by-id/usb-Silicon_Labs_CP2102N_...`), 460800 baud; the user is in `dialout`.
Health good; 10.2 Hz, 400..528 points per turn, 5.1k samples/s (spec 5k), all 360 degrees, 0 bytes out of step;
farthest 4.8 m in the room (it sat among things on the desk: median 0.27 m). Also on the Jetson's USB: a "3D USB
Camera" (32e4:0035).
