"""Exercise the standalone diagnostic with fake Pi commands and no hardware."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


SCRIPT = Path(__file__).resolve().parent / "mapping" / "check_d435_rtabmap.sh"
DEVICE = """Device info:
    Name                          : \tIntel RealSense D435
    Firmware Version              : \t5.12.12.100
    Recommended Firmware Version  : \t5.17.0.10
    Usb Type Descriptor           : \t3.2
"""


@unittest.skipUnless(shutil.which("bash") and os.name == "posix", "requires Bash on Linux")
class PiMappingTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)
        self.command("vcgencmd", """
            case "$1" in
                get_throttled) echo "throttled=$FLAGS" ;;
                measure_temp) echo "temp=57.4'C" ;;
            esac
        """)
        self.command("pgrep", 'exit "$BUSY"')
        self.command("pkg-config", "echo 2.56.5")
        self.command("ldconfig", "echo 'librealsense2.so => /usr/local/lib/librealsense2.so'")
        self.command("ldd", """
            case "$1" in
                */rtabmap) echo "librtabmap_core.so.0.25 => /opt/lib/librtabmap_core.so.0.25" ;;
                /opt/lib/librtabmap_core.so.0.25) echo "librealsense2.so => $SDK" ;;
                *) exit 1 ;;
            esac
        """)
        self.command("rs-enumerate-devices", """
            touch enumerated
            printf '%s\\n' "$DEVICE"
        """)
        self.command("rtabmap", """
            echo "$LIBGL_ALWAYS_SOFTWARE $LP_NUM_THREADS $QT_QPA_PLATFORM $NO_AT_BRIDGE ${MESA_GL_VERSION_OVERRIDE-unset}" > launched
        """)

    def command(self, name, body):
        path = self.folder / name
        path.write_text("#!/bin/sh\n" + body + "\n")
        path.chmod(0o755)

    def run_check(self, *args, **overrides):
        env = dict(PATH=str(self.folder) + ":/usr/bin:/bin", FLAGS="0x0", BUSY="1",
                   DEVICE=DEVICE, MESA_GL_VERSION_OVERRIDE="3.3", DISPLAY=":0",
                   SDK="/usr/local/lib/librealsense2.so")
        env.update(overrides)
        return subprocess.run(["bash", str(SCRIPT), *args], cwd=self.folder, env=env,
                              text=True, capture_output=True, timeout=10)

    def test_tabbed_usb_and_firmware(self):
        result = self.run_check()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("USB 3.2", result.stdout)
        self.assertIn("5.12.12.100", result.stdout)
        self.assertIn("5.17.0.10", result.stderr)
        self.assertFalse((self.folder / "launched").exists())

    def test_power_under_load(self):
        result = self.run_check("--power", FLAGS="0x50005")
        self.assertEqual(result.returncode, 1)
        for label in ("undervoltage", "throttling"):
            self.assertIn("Active " + label, result.stderr)
            self.assertIn("Since boot: " + label, result.stderr)
        self.assertFalse((self.folder / "enumerated").exists())

    def test_history_only(self):
        result = self.run_check("--power", FLAGS="0x50000")
        self.assertEqual(result.returncode, 0)
        self.assertIn("Since boot: undervoltage", result.stderr)
        self.assertNotIn("Active", result.stderr)

    def test_gui_environment(self):
        result = self.run_check("--launch")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual((self.folder / "launched").read_text().strip(), "1 2 xcb 1 unset")

    def test_no_probe_when_in_use(self):
        result = self.run_check("--launch", BUSY="0")
        self.assertEqual(result.returncode, 1)
        self.assertFalse((self.folder / "enumerated").exists())
        self.assertFalse((self.folder / "launched").exists())

    def test_reject_bad_inputs_and_usb_from_another_device(self):
        bad_d435 = DEVICE.replace("3.2", "2.1")
        other = DEVICE.replace("D435", "D455")
        for changes in (dict(FLAGS="unknown"), dict(FLAGS="0x50005"), dict(DISPLAY=""),
                        dict(SDK="not found"), dict(DEVICE="No device detected"),
                        dict(DEVICE=other), dict(DEVICE=bad_d435 + other),
                        dict(DEVICE=DEVICE.replace("3.2", ""))):
            with self.subTest(changes=changes):
                result = self.run_check("--launch", **changes)
                self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
                self.assertFalse((self.folder / "launched").exists())
