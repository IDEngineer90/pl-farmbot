# Standalone RTAB-Map on the Raspberry Pi 5

This is the desktop mapping procedure reported working on **21 December 2026** with a D435 and no IMU or ROS. Use the Pi for mapping. The Samsung can continue running Hermes and the MSI can continue serving models. Neither laptop is needed to record the database.

**One camera owner at a time.** The desktop application opens the D435 directly. Park and secure the arm and carriage first. Stop the base, isolate drive power and shut down PL3.7.py and RealSense Viewer normally before starting the GUI. PL's obstacle monitoring is unavailable while PL is closed. Use a stationary camera or a controlled handheld survey for initial testing. Do not drive the platform using this procedure.

## Run the checks

From the existing checkout on the Pi, start with a power check. This command never touches the camera and can also run over SSH while mapping.

```bash
cd /home/pi/Desktop/PL
bash mapping/check_d435_rtabmap.sh --power
```

The reported `throttled=0x50005` means **active undervoltage and throttling**, with both conditions also recorded since boot. Fix the power supply first. Use a suitable 5 V, 5 A USB-PD supply such as the official Pi 27 W supply and active cooling. After a clean reboot check for `0x0` at idle and again under camera and mapping load. A detected 5 A supply raises the Pi 5 USB budget automatically. Leave the USB current override alone. It cannot fix undervoltage.

With camera owners closed, run the full check as the normal desktop user. The last command repeats the check and launches the GUI on the Pi desktop or VNC display.

```bash
bash mapping/check_d435_rtabmap.sh
bash mapping/check_d435_rtabmap.sh --launch
```

The single script also works if copied to the Desktop. It checks the executable and its actual shared library dependencies, looks for known camera owners, and queries USB and firmware per D435. It accepts tabs and spaces around the USB descriptor. Enumeration checks device access. Verify live frames separately in the GUI. Process detection is best effort. Close any other camera clients, including custom programs, yourself.

The script exits with 1 on failed checks, 2 for invalid arguments and 0 on successful checks. Historical flags alone produce warnings. The launcher refuses active throttling flags or an absent X display. It sets the following for the GUI process only, leaving shell aliases, saved preferences, firmware, boot settings and databases untouched.

| Variable | Value | Reason on this Pi |
| --- | --- | --- |
| QT_QPA_PLATFORM | xcb | Use X11 or XWayland after EGL context failures |
| LIBGL_ALWAYS_SOFTWARE | 1 | Avoid the observed GPU rendering crash |
| LP_NUM_THREADS | 2 | Limit CPU rendering threads |
| NO_AT_BRIDGE | 1 | Suppress accessibility bridge warnings |

The launcher unsets MESA_GL_VERSION_OVERRIDE. Forcing GL 3.3 previously opened the window and then crashed during mapping.

## Reproduce the working camera profile

Select **Detection → Select source → RGB-D camera → RealSense D400**. Open **Window → Preferences → Source → RGB-D → RealSense2**. Use the RealSense2 driver. Click Apply before Test and save the configuration from the File menu. The script does not set these preferences automatically.

| Setting | Working value |
| --- | --- |
| IR mode | On |
| Use depth image in IR mode | On |
| IR emitter enabled | Off to avoid tracking projected dots |
| RGB/IR stream | 640 × 480 at 30 Hz |
| Separate depth fields | Leave unchanged for this D435 profile |
| Cloud decimation under GUI 3D rendering | 8 |
| Maximum display depth | 4 m |
| 3D Map and Odometry views | Closed while recording |

Infrared provides grayscale features and depth supplies geometry. Keep the expensive cloud views closed during capture. Rebuild the view from the saved database afterwards.

## Record and check a map

1. Confirm that the selected source is the live D400. Select **File → New database**, start detection and hold the camera still for one or two seconds.
2. For a handheld test, aim at textured, stationary objects about 0.5–4 m away. Turn slowly, starting with a quarter turn over three or four seconds. Avoid windows, blank walls and moving people. A yellow background means weak tracking. On red, stop and recover tracking in a previously seen area.
3. Return to the start. Inspect the path and loop closures instead of assuming a loop was accepted. Stop detection and close the database cleanly. The reported working directory is `~/Documents/RTAB-Map/`. Check the actual path in the GUI. Back up the closed database before editing it.
4. Reopen the database and use **Graph view** to inspect the trajectory and closure links. The File menu can export a 3D cloud, a 2D occupancy image, poses and images. Review the graph before applying post-processing to a copy.
5. Restart RTAB-Map, open a copy, confirm the live D400 source and select **Detection → Localization** before starting. Test at several known locations and orientations, including similar aisles. Record whether tracking recovers, how long it takes, and the position and heading errors. Opening a database alone proves only that it can be read.
6. To extend a map, use Mapping mode on a separate copy. Confirm the new trajectory joins the old graph correctly before retaining it.

During capture use a second terminal for monitoring.

```bash
watch -n 2 'vcgencmd measure_temp; vcgencmd measure_clock arm; vcgencmd get_throttled'
```

At 30 Hz the frame interval is about 33 ms. Use Window → Statistics to check odometry time and dropped frames. Aim for processing comfortably within that interval and RTAB-Map updates within the selected detection interval. A stationary camera can produce no new nodes. Low clock speed alone does not establish throttling.

| Symptom | First check |
| --- | --- |
| OpenNI2 error or database playback | Reselect RealSense D400, Apply, save settings |
| No device or USB 2 | Close camera owners, check USB 3 cable and blue port, permissions, and SDK paths |
| GUI freezes as the cloud grows | Close 3D and odometry views, verify decimation and launcher settings |
| Too few inliers | Slow down, find texture, check IR emitter and frame time |
| Rejected loop closure | Inspect the graph and revisit a distinct area |
| Database repair after a crash | Preserve the original, inspect a copy and verify the recovered trajectory |

Only after the baseline is stable, try one change at a time. The reported experiments to consider were Vis/MaxFeatures at 1500 and 424 × 240 at 60 Hz. Check that the device offers the requested streams and that odometry stays under about 15 ms before trying 60 Hz.

## Installed versions and recovery

| Component | Reported configuration |
| --- | --- |
| Platform | Raspberry Pi 5, 8 GB, Raspberry Pi OS 64-bit Bookworm desktop |
| Camera | Intel RealSense D435, USB 3.2 at 5000 Mbit/s, firmware 5.12.12.100 |
| SDK | librealsense 2.56.5 in /usr/local/lib, RSUSB backend |
| RTAB-Map | 0.25.5 reported from a source build in /usr/local with RealSense2 and TORO |
| GPS | UM982 dual-antenna RTK planned, disconnected during the reported run |

The SDK reported 5.17.0.10 as its firmware recommendation. Keep firmware maintenance separate. Confirm the camera model, installed SDK and current vendor guidance with stable power first. The checker never flashes a device.

For reproducibility record the actual source revisions before rebuilding. A version string alone may refer to a development snapshot. Skip this section on a working installation.

```bash
git -C ~/librealsense rev-parse HEAD
git -C ~/rtabmap rev-parse HEAD
pkg-config --modversion realsense2
ldconfig -p | grep librealsense2
ldd /usr/local/lib/librtabmap_core.so | grep realsense
```

For recovery use the recorded revisions of [librealsense](https://github.com/realsenseai/librealsense) and [RTAB-Map](https://github.com/introlab/rtabmap) in those two source directories. Avoid mixing SDK installations. Install the build dependencies on Bookworm as needed.

```bash
sudo apt update
sudo apt install -y git cmake build-essential pkg-config libssl-dev \
  libusb-1.0-0-dev libudev-dev libgtk-3-dev libglfw3-dev libgl1-mesa-dev libglu1-mesa-dev \
  libopencv-dev libpcl-dev libvtk9-qt-dev libsqlite3-dev libproj-dev qtbase5-dev \
  libqt5svg5-dev libeigen3-dev
```

Rebuild the SDK only if needed. This installs the C++ SDK and utilities. Keep the existing PL Python environment separate and verify pyrealsense2 compatibility after any SDK changes.

```bash
cd ~/librealsense &&
sudo ./scripts/setup_udev_rules.sh &&
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DFORCE_RSUSB_BACKEND=ON \
  -DBUILD_EXAMPLES=ON -DBUILD_GRAPHICAL_EXAMPLES=ON &&
cmake --build build -j3 &&
sudo cmake --install build &&
sudo ldconfig
```

Configure RTAB-Map after the SDK. Inspect the CMake summary and verify RealSense2 support is enabled with the intended SDK.

```bash
cmake -S ~/rtabmap -B ~/rtabmap/build -DCMAKE_BUILD_TYPE=Release \
  -DWITH_REALSENSE2=ON -DBUILD_TESTING=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF
```

Only after confirming the summary, build and install. If the compiler is killed for lack of memory, resume with fewer parallel jobs.

```bash
cmake --build ~/rtabmap/build -j4 &&
sudo cmake --install ~/rtabmap/build &&
sudo ldconfig
```

## Boundary with Phase 4 and GPS

The standalone GUI records a database. It does not publish the synchronized base pose and occupancy grid consumed by [Phase 4](../README_PHASE4.md#indoor-rtab-map). The PL-owned depth-only worker and the ROS 2 adapter are separate paths. Do not start either alongside this direct-camera procedure.

The [native shared-camera bridge](NATIVE.md) adds a separate, opt-in PL-owned path for tracking and obstacle detection. Calibrate the parked wrist-to-base transform, validate a timestamped grid and base pose in the same frame, reject stale tracking and jumps, and measure translation, turn and restart errors against independent references. Keep live dispatch disabled throughout commissioning. An exported image or camera pose cannot authorize a drive.

For future UM982 work, measure the antenna baseline and offsets, verify time synchronization, RTK corrections and heading quality, then calibrate the local map against surveyed references. GPS inventory tags can be stored separately. For graph optimization with GPS priors, plan a compatible optimizer such as g2o or GTSAM and a timestamped GPS input with realistic uncertainties. Installing an optimizer alone does not connect GPS to the desktop application.

### References

- [Pi throttling flag definitions](https://www.raspberrypi.com/documentation/computers/os.html#get_throttled) and [Pi 5 USB power](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html#power-supply)
- [RTAB-Map installation](https://github.com/introlab/rtabmap/wiki/Installation) and [database tools](https://github.com/introlab/rtabmap/wiki/Tools)
- [RTAB-Map GPS priors in the ROS 2 integration](https://github.com/introlab/rtabmap_ros/blob/ros2/rtabmap_slam/doc/rtabmap.md)
