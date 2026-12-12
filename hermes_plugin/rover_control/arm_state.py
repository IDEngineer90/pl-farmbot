# arm_state.py - mandatory AR4 arm initialization/calibration state
# machine. Exists so "the arm must be calibrated before it moves" is
# enforced by this process itself, independent of whether the calling
# LLM remembers it already called arm_initialize this session - every
# arm_move_* tool checks ArmState.require_ready() itself; nothing here
# trusts the caller's memory.
#
# Calibration validity lives ONLY in this process's RAM, never restored
# from disk - a restarted Hermes process always comes back at
# CALIBRATION_REQUIRED (once reconnected), since nothing on disk can
# prove the Teensy wasn't power-cycled, reflashed, or physically moved
# while this process was down. See invalidate()'s docstring for the
# full list of events that force this same reset while running.

import threading
import time

from fault_log import log_fault

STATES = (
    "DISCONNECTED", "CONNECTED", "INITIALIZING", "PARAMETERS_LOADED",
    "CALIBRATION_REQUIRED", "CALIBRATING", "VERIFYING", "READY",
    "FAULT", "EMERGENCY_STOP",
)

# States that are already "worse" than CALIBRATION_REQUIRED - invalidate()
# must not downgrade out of these back up to CALIBRATION_REQUIRED.
_WORSE_THAN_CALIBRATION_REQUIRED = ("DISCONNECTED", "FAULT", "EMERGENCY_STOP")


class ArmState:
    def __init__(self):
        self._lock = threading.RLock()
        self._state = "DISCONNECTED"
        self._fault = None
        self._firmware_info = {}
        self._calibrated_axes = []
        self._last_calibration_ts = None

    # ------------------------------------------------------------------
    # Reads
    # ------------------------------------------------------------------
    def get(self):
        with self._lock:
            return self._state

    def snapshot(self):
        with self._lock:
            return {
                "state": self._state,
                "movement_allowed": self._state == "READY",
                "fault": self._fault,
                "firmware": dict(self._firmware_info),
                "calibrated_axes": list(self._calibrated_axes),
                "last_calibration": self._last_calibration_ts,
            }

    def require_ready(self):
        """None if READY, else the exact rejection shape movement tools
        must return - calling code should return this as-is (via
        json.dumps), not pass it through this project's plain
        {"error": "..."} _error() helper, since the caller needs the
        structured state/required_action fields too."""
        with self._lock:
            if self._state == "READY":
                return None
            return {
                "success": False,
                "error": "ARM_NOT_CALIBRATED",
                "state": self._state,
                "movement_allowed": False,
                "required_action": "arm_initialize",
            }

    # ------------------------------------------------------------------
    # Transitions
    # ------------------------------------------------------------------
    def _set(self, state, fault=None):
        assert state in STATES, state
        self._state = state
        self._fault = fault

    def note_disconnected(self, reason=None):
        with self._lock:
            self._set("DISCONNECTED", fault=reason)
            self._calibrated_axes = []
            self._last_calibration_ts = None

    def note_connected(self):
        """A fresh connection was just established. Connecting proves
        NOTHING about calibration validity by itself (the Teensy could
        have just been power-cycled or reflashed) - always lands on
        CALIBRATION_REQUIRED via invalidate(), never READY."""
        with self._lock:
            self._set("CONNECTED")
            self.invalidate("fresh connection - calibration state unknown", _already_locked=True)

    def invalidate(self, reason, _already_locked=False):
        """Drop calibration validity. Call this on: Teensy restart/power
        loss, firmware update, serial comms failure, emergency stop,
        unexpected controller reset, encoder discrepancy/lost steps,
        failed calibration, or suspected mechanical collision - per this
        feature's spec, calibration must NEVER be treated as still valid
        just because a JSON file on disk says so.

        Leaves DISCONNECTED/FAULT/EMERGENCY_STOP alone (those are
        already worse than CALIBRATION_REQUIRED) rather than "upgrading"
        them back to CALIBRATION_REQUIRED."""
        def _do():
            self._calibrated_axes = []
            self._last_calibration_ts = None
            if self._state not in _WORSE_THAN_CALIBRATION_REQUIRED:
                self._set("CALIBRATION_REQUIRED", fault=reason)
            log_fault("arm_fault", f"calibration invalidated: {reason}")

        if _already_locked:
            _do()
        else:
            with self._lock:
                _do()

    def enter_fault(self, reason):
        with self._lock:
            self._set("FAULT", fault=reason)
            self._calibrated_axes = []
            self._last_calibration_ts = None
        log_fault("arm_fault", reason)

    def enter_emergency_stop(self, reason):
        with self._lock:
            self._set("EMERGENCY_STOP", fault=reason)
            self._calibrated_axes = []
            self._last_calibration_ts = None
        log_fault("arm_fault", f"EMERGENCY_STOP: {reason}")

    def observe_reply(self, reply):
        """Call this on every move/calibrate/home reply this process
        gets back. A physical E-stop press sets flag:"EB" on the very
        next robot_pos reply (teensy81.ino:5390-5394,
        EstopProg/sendRobotPosRaw) - msg is still "robot_pos", so without
        this check that reply looks EXACTLY like a normal successful
        move to every other piece of code here. Returns True if an
        emergency stop was detected."""
        if isinstance(reply, dict) and reply.get("flag") == "EB":
            self.enter_emergency_stop("physical E-stop button pressed (flag=EB in a robot_pos reply)")
            return True
        return False

    def observe_replies(self, replies):
        """observe_reply() over an iterable of {"reply": ...} stage dicts
        (home_robot()/home_joints_ordered()'s own return shape) or plain
        reply dicts - whichever is simplest for the caller to pass."""
        detected = False
        for item in replies:
            reply = item.get("reply") if isinstance(item, dict) and "reply" in item else item
            if self.observe_reply(reply):
                detected = True
        return detected

    def set_firmware_info(self, info):
        with self._lock:
            self._firmware_info = dict(info) if isinstance(info, dict) else {}

    def advance(self, state):
        """Plain forward transition for arm_initialize's own steps
        (INITIALIZING -> PARAMETERS_LOADED -> CALIBRATING -> VERIFYING ->
        READY) - no invalidation side effect, just moves the marker."""
        with self._lock:
            self._set(state)

    def mark_calibrated(self, axes):
        """Merge axes into the calibrated set (not replace) - re-homing
        a subset via arm_home_ordered/arm_home_joints shouldn't erase
        the record of other axes already calibrated this session."""
        with self._lock:
            self._calibrated_axes = sorted(set(self._calibrated_axes) | set(int(a) for a in axes))
            self._last_calibration_ts = time.time()


ARM_STATE = ArmState()
