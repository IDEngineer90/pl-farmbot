# UM982 + native RTAB-Map: stationary bring-up

The existing `gnss_rtk.py` remains the only serial reader, and the existing
Hermes `platform_get_gps` tool obtains data through PL's control bridge.
`ROVER_GNSS=1` enables raw receiver telemetry without selecting a localization
producer. Native RTAB-Map remains the sole writer of `localization.json` and
`local_map.json` in this setup. The older `ROVER_GNSS_VO=1` mode is unchanged
and remains incompatible with native RTAB-Map.

## Enable on the Pi

Keep the platform stopped in MANUAL, physically isolate the drives for the
stationary check, and keep the arm parked. Close today's serial test program
first: PL must be the only process reading the UM982 serial port. Use the actual
port and baud that succeeded in the receiver test, preferably a stable
`/dev/serial/by-id/...` path (not a guessed ttyUSB number).

```sh
ls -l /dev/serial/by-id/
export ROVER_GNSS=1
export ROVER_RTAB_RGBD=1
unset ROVER_GNSS_VO
# Replace both values with the results of the actual receiver test:
export RTK_PORT=/dev/serial/by-id/REPLACE_WITH_UM982_DEVICE
export RTK_BAUD=115200
```

115200 is the existing project default, not a claim about today's test.
The RTK receiver may use a different rate. If PL is launched by a service,
set the variables in that service's environment, not only in the shell.
Keep the existing mapping, camera and calibrated localization configuration;
do not set any verification flag to true. Restart PL through its normal
launch procedure. Do not start a second GNSS reader. NTRIP corrections are
forwarded by the existing driver only when both NTRIP credentials are set.
Use the existing private environment for credentials.

## Check with Hermes (no movement)

1. `platform_get_status`: MANUAL, stopped, native RGB-D still enabled.
2. `platform_get_gps`: coordinates, raw heading, fix quality, satellites,
   HDOP, raw heading quality, and ages. Check that ages update during several
   calls, not just that the receiver opened.
3. Position freshness means a recent supported GGA fix, not verified robot
   pose. `rtk_fixed` additionally requires GGA quality 4.
   `heading_fresh` only means a recent finite GNHPR heading was received;
   it does not prove correct mounting direction or heading-solution quality.
   The raw response always has `verified=false`.
4. Verify the existing RTAB-Map pose continues updating normally, with the
   same map ID and source. Perform a stationary recording/check only.
5. With drives still isolated, interrupt GNSS input; after two seconds, the
   raw freshness flags must go false and RTAB-Map must continue independently.
   If the USB receiver is physically unplugged and reattached, restart PL;
   live serial reconnection is not implemented by this change. Replay a
   GGA no-fix message or inspect a naturally lost fix to confirm position is
   cleared immediately.

The telemetry flag does not turn on GPS waypoint steering or change the
legacy AUTO loop, Phase 4, mapping configuration, arm, or motor firmware.
Do not enable AUTO merely to test the receiver. Once stationary tests pass,
measure antenna baseline, body-to-antenna offset and heading direction,
validate correction status and timestamps, then survey an ENU/map transform.
Only after that should GPS outdoor navigation or GPS-linked map coordinates
be commissioned. Do not feed raw latitude/longitude into metric map x/y.

## Local regression tests

```sh
python -m unittest -v test_gnss_telemetry test_gnss_vo_fusion
python -m py_compile PL3.7.py gnss_rtk.py gnss_telemetry.py serial_ports.py
```

These are hardware-free tests, not a substitute for the stationary Pi check.
