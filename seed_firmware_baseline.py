# seed_firmware_baseline.py
#
# One-time: register the firmware already running on the real hardware as
# robot_firmware's build v1 for each target, so firmware_get_version/
# firmware_list_targets don't report empty history for firmware that's
# already deployed and running. Run this ONCE on the Pi, after
# robot_firmware is set up (ROVER_PROJECT_DIR, arduino-cli + both cores
# installed) and BEFORE the first real firmware_build call through a live
# agent.
#
# Calls firmware_build directly as a plain Python function, not through a
# Hermes tool call - pasting a 248KB .ino file through a chat turn just to
# seed history would be wasteful and pointless when this is a one-time,
# mechanical operation with no judgment involved.
#
# Does NOT touch either board - firmware_build only compiles a local
# copy, it never flashes (firmware_upload/firmware_verify are what touch
# hardware, and this script never calls them). If the real device's code
# has since drifted from these two files, re-run this with corrected
# source before trusting firmware_restore's "last known good" fallback.
#
# Requires ARrobots/ (gitignored, same Annin Robotics licensing reason as
# AR4_teensy41_sketch_v6.5/) to already be present on whatever machine
# runs this - robot_firmware/tools.py imports rover_control.tools at
# module load time, which imports ARrobots.ARrobot. If that's missing,
# this fails at import with a clear ModuleNotFoundError, not partway
# through either build.

import os
import sys

_PROJECT_DIR = os.path.dirname(os.path.abspath(__file__))
if _PROJECT_DIR not in sys.path:
    sys.path.insert(0, _PROJECT_DIR)
os.environ.setdefault("ROVER_PROJECT_DIR", _PROJECT_DIR)

_PLUGIN_DIR = os.path.join(_PROJECT_DIR, "hermes_plugin")
if _PLUGIN_DIR not in sys.path:
    sys.path.insert(0, _PLUGIN_DIR)

from robot_firmware import tools as firmware_tools  # noqa: E402

SEEDS = {
    "mega": "IDGPMotorAccelWithDigger_v2/IDGPMotorAccelWithDigger_v2.ino",
    "teensy41": "AR4_teensy41_sketch_v6.5/AR4_teensy41_sketch_v6.5.ino",
}


def main():
    for target, rel_path in SEEDS.items():
        path = os.path.join(_PROJECT_DIR, rel_path)
        if not os.path.isfile(path):
            print(f"[{target}] SKIPPED - not found: {path}")
            continue
        with open(path) as f:
            source = f.read()
        print(f"[{target}] building from {rel_path} ({len(source)} bytes)...")
        result = firmware_tools.firmware_build({
            "target": target,
            "source": source,
            "revision": "baseline-import",
        })
        print(f"[{target}] {result}")


if __name__ == "__main__":
    main()
