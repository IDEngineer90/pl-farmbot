# schemas.py - one JSON-schema dict per tool. The "description" fields are
# what the LLM actually reads to decide when to call each tool - kept
# specific about what each one does and does NOT do (bounded pulse,
# read-only, etc.) rather than generic, since that's exactly the kind of
# detail that prevents a tool being mis-used.

TOOL_SCHEMAS = {

    "platform_get_status": {
        "name": "platform_get_status",
        "description": (
            "Read the mobile platform's current mode (AUTO/MANUAL), "
            "precision-mode state, last drive command sent, and whether "
            "GPS has a position fix. rtk_mission reports detour state, run ID, "
            "event sequence and recent events, assist availability and hold reason. "
            "Read-only; check this before suggesting a detour or reporting arrival."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "platform_get_gps": {
        "name": "platform_get_gps",
        "description": (
            "Read the latest UM982 measurements and ages when configured. Raw "
            "GPS diagnostics do not authorize movement. Use robot_localize for fused pose."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "platform_drive": {
        "name": "platform_drive",
        "description": (
            "Pulse the platform's wheels in one direction for a "
            "BOUNDED duration (max 5 seconds, enforced by the bridge "
            "regardless of what is requested) then auto-stop. The stop "
            "deadline is RENEWABLE, not additive: calling this again "
            "before the previous pulse's deadline arrives slides that "
            "deadline forward from now (and applies the newly requested "
            "direction immediately) instead of stopping first or "
            "stacking durations on top of what was already pending - so "
            "repeated calls read as one continuous move, never a longer "
            "unattended one. It still always auto-stops within 5 "
            "seconds of the LATEST call if no further call renews it, "
            "and obstacle detection or platform_stop can cut movement "
            "short at any time regardless of the deadline. Only takes "
            "effect in MANUAL mode. For ANY request phrased as a total "
            "duration longer than one pulse (e.g. \"move forward for 11 "
            "seconds\"), call platform_drive_timed ONCE instead of "
            "calling this repeatedly and adding durations yourself - "
            "chaining platform_drive calls depends on how fast you "
            "respond and can leave real gaps between calls; "
            "platform_drive_timed does not."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "direction": {"type": "string", "enum": ["forward", "back", "left", "right"]},
                "duration_s": {"type": "number", "minimum": 0.1, "maximum": 5.0,
                               "description": "Pulse length in seconds, capped at 5.0. Call again before it expires to renew the deadline and keep moving."}
            },
            "required": ["direction"]
        }
    },

    "platform_drive_timed": {
        "name": "platform_drive_timed",
        "description": (
            "Drive the platform continuously in one direction for up to "
            "18 seconds in ONE call. Unlike platform_drive (a single "
            "bounded pulse you must re-call to extend, and whose "
            "duration you'd otherwise have to add up yourself across "
            "several calls - which OVERCOUNTS whenever renewed pulses "
            "overlap), this starts a deterministic LOCAL controller on "
            "the robot that keeps the movement going on its own, "
            "renewing well ahead of each internal pulse's own expiry, "
            "against a single absolute time deadline set up front - NOT "
            "dependent on how fast you call it or respond. Use this "
            "instead of calling platform_drive repeatedly for one long "
            "move. It still obeys every existing safety mechanism "
            "(obstacle detection, platform_stop/robot_stop, mode "
            "changes, maintenance mode) - any of those ends this "
            "request's movement immediately and PERMANENTLY; it will "
            "NOT resume on its own afterward, even if the condition "
            "that stopped it clears - call platform_drive_timed again "
            "if you want to try the rest of the move. Calling this "
            "again before the current one finishes replaces it (does "
            "not run two at once). Only takes effect in MANUAL mode."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "direction": {"type": "string", "enum": ["forward", "back", "left", "right"]},
                "duration_s": {"type": "number", "minimum": 0.1, "maximum": 18.0,
                               "description": "Total continuous movement time in seconds, up to 18.0 - one absolute deadline, not a per-call pulse length."}
            },
            "required": ["direction"]
        }
    },

    "platform_stop": {
        "name": "platform_stop",
        "description": "Immediately stop the platform's wheels.",
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "platform_enter_maintenance": {
        "name": "platform_enter_maintenance",
        "description": (
            "Stop the platform and release its base-Arduino USB connection "
            "so the robot_firmware plugin can flash new firmware onto it. "
            "While engaged, platform_drive/platform_stop/platform_third_motor/"
            "platform_set_precision are all refused outright - call "
            "platform_exit_maintenance to resume normal operation. Only call "
            "this as part of a firmware_upload/firmware_verify sequence, not "
            "on its own."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "platform_exit_maintenance": {
        "name": "platform_exit_maintenance",
        "description": (
            "Reconnect the base-Arduino USB connection and resume accepting "
            "drive/stop/third_motor/set_precision commands, undoing "
            "platform_enter_maintenance."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "platform_set_precision": {
        "name": "platform_set_precision",
        "description": "Turn the platform's precision (slow/fine) driving mode on or off.",
        "parameters": {
            "type": "object",
            "properties": {"on": {"type": "boolean"}},
            "required": ["on"]
        }
    },

    "platform_third_motor": {
        "name": "platform_third_motor",
        "description": (
            "Pulse the third motor (digger auger) in one direction for a "
            "short, BOUNDED duration (max 5 seconds, enforced by the "
            "bridge). Not continuous and NOT renewable like "
            "platform_drive - calling this again starts an independent "
            "new timer rather than sliding a shared deadline, so call "
            "again to keep it running."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "direction": {"type": "string", "enum": ["up", "down"]},
                "duration_s": {"type": "number", "minimum": 0.1, "maximum": 5.0}
            },
            "required": ["direction"]
        }
    },

    "platform_set_third_speed": {
        "name": "platform_set_third_speed",
        "description": "Set the third motor's speed preset for subsequent platform_third_motor calls.",
        "parameters": {
            "type": "object",
            "properties": {"speed": {"type": "string", "enum": ["slow", "medium", "fast"]}},
            "required": ["speed"]
        }
    },

    "platform_capture_image": {
        "name": "platform_capture_image",
        "description": (
            "Capture one color + depth frame pair from the robot's "
            "eye-in-hand RealSense camera and save them as image files. "
            "Returns a capture_id along with color_image_path and "
            "depth_image_path (a colorized depth visualization) - hand "
            "color_image_path to a vision/object-recognition tool to get "
            "labels and pixel locations, then call platform_get_depth "
            "with THIS capture_id and a pixel from that result to get the "
            "real-world distance there. Each capture_id stays valid for a "
            "few minutes and is then discarded - if platform_get_depth "
            "says it's unknown/expired, capture again. Does not move "
            "anything."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "platform_get_depth": {
        "name": "platform_get_depth",
        "description": (
            "Get the real-world distance (meters) at a pixel (x, y) in "
            "the color image from a SPECIFIC platform_capture_image call, "
            "identified by capture_id - always pass the capture_id that "
            "call returned, not an assumption that it was the most recent "
            "one. Fails if that capture_id is unknown/expired or the "
            "pixel has no valid depth reading."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "capture_id": {"type": "string", "description": "From a prior platform_capture_image call."},
                "x": {"type": "integer", "description": "Pixel column in that capture's color image."},
                "y": {"type": "integer", "description": "Pixel row in that capture's color image."}
            },
            "required": ["capture_id", "x", "y"]
        }
    },

    "platform_describe_image": {
        "name": "platform_describe_image",
        "description": (
            "Get a natural-language description of an image from Moondream "
            "(a vision-language model running via Ollama on a separate "
            "machine on the network, NOT on the robot). Independently "
            "callable - image_path is optional: omit it and this captures "
            "a fresh color image itself first (same camera/bridge as "
            "platform_capture_image); pass it to describe a SPECIFIC "
            "earlier capture instead (color_image_path for the real scene, "
            "or depth_image_path for a false-color depth visualization - "
            "the tool automatically warns the model when it's the latter "
            "so it doesn't report fake colors). Optionally pass a specific "
            "question instead of the generic default. Fails if that image "
            "file has since been evicted (same lifetime as "
            "platform_get_depth's capture_id - capture again if so) or the "
            "remote Moondream/Ollama server is unreachable."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "image_path": {
                    "type": "string",
                    "description": "Optional - color_image_path/depth_image_path from a prior platform_capture_image result. Omit to capture a fresh color image automatically."
                },
                "question": {
                    "type": "string",
                    "description": "Optional - defaults to a generic scene description prompt."
                }
            },
            "required": []
        }
    },

    "mission_create": {
        "name": "mission_create",
        "description": (
            "Define a brand-new mission from an explicit list of tasks "
            "(same shape as mission.json: each task has id/type, plus "
            "lat/lon/radius_m for a 'goto' or steps for an 'action'), "
            "instead of using the mission.json file on disk. Does not "
            "touch mission.json itself. Sets mission status to "
            "not_started - call mission_start to actually begin it."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "tasks": {
                    "type": "array",
                    "items": {"type": "object"},
                    "minItems": 1,
                    "description": "List of task objects, same shape as mission.json's \"mission\" array."
                }
            },
            "required": ["tasks"]
        }
    },

    "mission_start": {
        "name": "mission_start",
        "description": (
            "Begin the current mission (status -> running). Required "
            "before mission_start_current_task/mission_complete_task will "
            "do anything - both are rejected while the mission is "
            "not_started, paused, cancelled, or completed. Fails if the "
            "mission was cancelled or already completed - create or reset "
            "one first. This only changes logical mission state; physical RTK "
            "navigation requires a separate local reviewed AUTO start."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "mission_pause": {
        "name": "mission_pause",
        "description": (
            "Pause the running mission AND actually stop the platform "
            "(not just a status flag) - a real safety action, not "
            "cosmetic. Task-level calls (mission_start_current_task/"
            "mission_complete_task) are rejected while paused. Fails if "
            "the mission isn't currently running."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "mission_resume": {
        "name": "mission_resume",
        "description": (
            "Resume a paused mission (status -> running). Does NOT "
            "restart any motion itself - that's a separate, explicit next "
            "step (drive/arm move, or mission_start_current_task). Fails "
            "if the mission isn't currently paused."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "mission_cancel": {
        "name": "mission_cancel",
        "description": (
            "Cancel the mission entirely (status -> cancelled) and stop "
            "the platform. Permanent for this mission - mission_resume "
            "won't bring it back; mission_create or mission_reset starts "
            "a new one."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "mission_get_progress": {
        "name": "mission_get_progress",
        "description": (
            "Read full mission state: mission-level status (not_started/"
            "running/paused/cancelled/completed), which task is current, "
            "its full definition and status, how many tasks are done/"
            "failed out of the total, and every task's status. Read-only."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "mission_start_current_task": {
        "name": "mission_start_current_task",
        "description": "Mark the current mission task in_progress. Call this when starting work on it; safe to call again if already in_progress. Requires the mission itself to be running (mission_start first).",
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "mission_complete_task": {
        "name": "mission_complete_task",
        "description": (
            "Mark the current mission task done/failed/skipped and "
            "advance to the next task (marking the mission itself "
            "completed if that was the last one). Also automatically "
            "writes a robot_log_event record (task 'mission:<task_id>') "
            "so mission progress and the permanent history log never "
            "need two separate calls - pass capture_id here too if you "
            "have evidence to archive with it. Does NOT retry a failed "
            "task automatically - that decision is yours. Requires the "
            "mission to be running. A GPS goto cannot be marked done by this tool; "
            "only the local RTK navigator can commit verified arrival."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "outcome": {"type": "string", "enum": ["done", "failed", "skipped"]},
                "notes": {"type": "string"},
                "capture_id": {"type": "string", "description": "Optional - from a recent platform_capture_image call."}
            },
            "required": ["outcome"]
        }
    },

    "mission_reset": {
        "name": "mission_reset",
        "description": "Reload mission.json and reset EVERY task back to pending - for starting the same mission over from scratch, not for resuming one. Use carefully.",
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "robot_log_event": {
        "name": "robot_log_event",
        "description": (
            "Permanently record a significant moment - a completed or "
            "failed task step, or any notable event worth keeping - for "
            "history, reviewing what the agent did, and future agent "
            "development. Unlike platform_capture_image's results (which "
            "expire after a few minutes), this is never auto-deleted. "
            "Pass a capture_id from a still-recent platform_capture_image "
            "call to archive that evidence alongside the record; omit it "
            "for a plain text event. If that capture_id has already "
            "expired, the event is still logged, just without images - "
            "use this for things actually worth keeping, not routine "
            "status checks (use platform_get_status/robot_stop results "
            "for those instead)."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "task": {"type": "string", "description": "What this event is about, e.g. 'seedling_grab' or 'waypoint_2_arrival'."},
                "outcome": {"type": "string", "enum": ["success", "failure", "info"]},
                "notes": {"type": "string", "description": "Free-text detail."},
                "capture_id": {"type": "string", "description": "Optional - from a recent platform_capture_image call, to archive its images with this record."}
            },
            "required": ["task", "outcome"]
        }
    },

    "robot_stop": {
        "name": "robot_stop",
        "description": (
            "Immediately stop EVERYTHING - platform wheels, third motor, "
            "and the AR4 arm, in one call. Use this any time something "
            "needs to stop right now and you don't want to figure out "
            "which subsystem is moving. Combines platform_stop + arm_stop; "
            "call those individually only if you specifically want one "
            "subsystem left alone. The arm stop invalidates calibration; "
            "a sent stop request is not confirmation of physical standstill."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "arm_get_pose": {
        "name": "arm_get_pose",
        "description": "Read the AR4 arm's current Cartesian pose [x, y, z, rx, ry, rz] in mm/degrees. Read-only.",
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "arm_get_joints": {
        "name": "arm_get_joints",
        "description": "Read the AR4 arm's current J1-J6 joint angles in degrees. Read-only.",
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "arm_move_joints": {
        "name": "arm_move_joints",
        "description": (
            "Move the AR4 arm to absolute J1-J6 joint angles (degrees). "
            "Refused outright (ARM_NOT_CALIBRATED) unless arm_initialize "
            "has already reached the READY state, and (AXES_NOT_CALIBRATED) "
            "unless J1-J6 specifically are in the calibrated set - check "
            "arm_get_status first if unsure. Also rejected (not clamped) if "
            "any angle is outside this robot's real calibrated axis limits - "
            "call arm_get_joints first if unsure of a safe starting point."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "joints": {"type": "array", "items": {"type": "number"}, "minItems": 6, "maxItems": 6},
                "speed": {"type": "number", "minimum": 1, "maximum": 100, "default": 25,
                          "description": "Percent of max speed."}
            },
            "required": ["joints"]
        }
    },

    "arm_move_joint_relative": {
        "name": "arm_move_joint_relative",
        "description": (
            "Move exactly one AR4 arm joint relative to its current firmware-reported angle. "
            "Use this for commands like 'move joint 3 by 5 degrees'; do not calculate absolute "
            "targets yourself. Joint numbers are 1-6 (not zero-based); signed degrees, not radians. "
            "The controller reads the live pose, holds all other joints and external axes, checks "
            "configured limits and READY/calibration for J1-J9, and refuses faults or invalid feedback. "
            "Default speed is 5 percent. Does NOT home, clear faults, retry or perform collision planning. "
            "Open-loop position is estimated from steps; ensure the workspace is clear."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "joint": {"type": "integer", "minimum": 1, "maximum": 6},
                "degrees": {"type": "number", "description": "Signed angle change in degrees; nonzero."},
                "speed": {"type": "number", "minimum": 1, "maximum": 100, "default": 5,
                          "description": "Percent of maximum speed."}
            },
            "required": ["joint", "degrees"],
            "additionalProperties": False
        }
    },

    "arm_move_cartesian": {
        "name": "arm_move_cartesian",
        "description": (
            "Move the AR4 arm to an absolute Cartesian pose [x,y,z,rx,ry,rz] "
            "in mm/degrees (joint-interpolated, firmware solves inverse "
            "kinematics). Refused outright (ARM_NOT_CALIBRATED) unless "
            "arm_initialize has already reached the READY state, and "
            "(AXES_NOT_CALIBRATED) unless J1-J6 specifically are in the "
            "calibrated set. Only a "
            "loose reach sanity-check is done here, not exact "
            "reachability - the firmware itself will reject an "
            "actually-unreachable pose with a kinematic error."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "x": {"type": "number"}, "y": {"type": "number"}, "z": {"type": "number"},
                "rx": {"type": "number"}, "ry": {"type": "number"}, "rz": {"type": "number"},
                "speed": {"type": "number", "minimum": 1, "maximum": 100, "default": 25}
            },
            "required": ["x", "y", "z", "rx", "ry", "rz"]
        }
    },

    "arm_get_ext_axes": {
        "name": "arm_get_ext_axes",
        "description": (
            "Read the AR4's external axes (J7/J8/J9 - a dig/slide "
            "carriage mechanism, separate from the 6-DOF arm's J1-J6) "
            "current position. Units: 0 = homed at the limit switch, "
            "the firmware's configured axisLimPos (from config_ext_axis) "
            "= fully extended - not raw motor steps or mm."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "arm_move_ext_axes": {
        "name": "arm_move_ext_axes",
        "description": (
            "Move the AR4's external axes (J7/J8/J9 carriage) to "
            "absolute positions, independent of the 6-DOF arm's J1-J6 "
            "pose (moving one never moves the other). Refused outright "
            "(ARM_NOT_CALIBRATED) unless arm_initialize has already "
            "reached the READY state, and (AXES_NOT_CALIBRATED) unless "
            "J7/J8/J9 specifically are in the calibrated set - this can "
            "happen even when movement_allowed is true, if arm_initialize "
            "was last run with include_ext_axes=false. Any of j7/j8/j9 "
            "left out holds that axis at its current reading instead of "
            "moving it - call arm_get_ext_axes first if unsure. Units "
            "are the same as arm_get_ext_axes (0 = home, axisLimPos = "
            "fully extended). Rejected (not clamped) if a given value is "
            "outside [0, axisLimPos] for that axis - this bound comes "
            "from this robot's saved config and is a loose sanity check, "
            "not independently bench-confirmed; the firmware's own limit "
            "switches are the real guard. Default speed is 25 percent, "
            "only use an operator-approved speed and path. Timeout or "
            "unconfirmed completion requires inspection; do not retry "
            "the move or automatically initiate homing."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "j7": {"type": "number"},
                "j8": {"type": "number"},
                "j9": {"type": "number"},
                "speed": {"type": "number", "minimum": 1, "maximum": 100, "default": 25,
                          "description": "Percent of max speed."}
            },
            "required": []
        }
    },

    "arm_get_status": {
        "name": "arm_get_status",
        "description": (
            "Read the arm controller's own state machine: connection "
            "state, firmware info from the last hello(), whether "
            "movement is currently allowed, which axes are calibrated, "
            "and (when connected) live joints/ext_axes/pose. Call this "
            "before attempting any movement - if movement_allowed is "
            "false, call arm_initialize first. This state is tracked by "
            "the controller itself, not by remembering a past tool "
            "result, so it survives even if nothing has moved recently."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "arm_initialize": {
        "name": "arm_initialize",
        "description": (
            "Mandatory one-time-per-session AR4 initialization and "
            "calibration. Required before arm_move_joints/"
            "arm_move_cartesian/arm_move_ext_axes will accept any "
            "movement - those are hard-refused until this reaches the "
            "READY state (check with arm_get_status). "
            "Call it FIRST with operator_confirmed left false (or "
            "omitted): this connects, validates firmware "
            "version/model/Configured status, loads this robot's "
            "calibrated parameters, configures the external axes, and "
            "checks the J1-J6 limit switches - nothing moves yet. It "
            "returns a message asking you to confirm with a human that "
            "the workspace is clear and the platform is stationary. "
            "Only call it AGAIN with operator_confirmed=true once that "
            "human has actually confirmed - this second call is what "
            "physically drives every joint to its limit switches (J9, "
            "then J7+J8, then J2 alone, then J1+J3+J4+J5+J6, in that "
            "fixed collision-safe order) and can take several minutes. "
            "Calibration is invalidated automatically by a disconnect, "
            "maintenance mode, a physical E-stop, or a failed move - "
            "after a failed or timed-out move, stop and inspect the "
            "robot first. Do not automatically retry or home. Run "
            "non-motion initialization only after verified standstill; "
            "physical calibration requires fresh human confirmation."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "operator_confirmed": {
                    "type": "boolean",
                    "default": False,
                    "description": (
                        "Only set true once a human has explicitly "
                        "confirmed the workspace is clear and the "
                        "platform is stationary - this is what allows "
                        "physical calibration motion to start."
                    )
                },
                "include_ext_axes": {
                    "type": "boolean",
                    "default": True,
                    "description": (
                        "If false, skips calibrating/configuring J7/J8/J9 "
                        "(the dig/slide carriage) and only calibrates the "
                        "6-DOF arm."
                    )
                }
            },
            "required": []
        }
    },

    "arm_home": {
        "name": "arm_home",
        "description": (
            "Run the AR4's full homing/calibration sequence - a REAL, "
            "physical action that drives axes to their limit switches, "
            "not cosmetic. Runs in the one fixed, collision-safe order: "
            "J9 alone, then J7+J8 together, then J2 alone (must run "
            "before J1), then J1+J3+J4+J5+J6 together. Required before "
            "trusting any absolute joint/pose/ext-axis reading or move "
            "after a power cycle or if positions look wrong - the arm "
            "has no absolute position sensors, only step counts from "
            "wherever it last homed. Takes up to several minutes. Make "
            "sure the arm's path to each limit switch is clear of "
            "obstacles/people before calling this. Refused outright "
            "unless operator_confirmed=true."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "operator_confirmed": {
                    "type": "boolean",
                    "default": False,
                    "description": (
                        "Must be explicitly true - only set this once a "
                        "human has confirmed the workspace is clear and "
                        "an operator is authorizing this physical move."
                    )
                },
                "include_ext_axes": {
                    "type": "boolean",
                    "default": True,
                    "description": (
                        "If false, skips homing J9 and J7/J8 (the "
                        "dig/slide carriage) and only homes the 6-DOF "
                        "arm (J1-J6)."
                    )
                }
            },
            "required": []
        }
    },

    "arm_home_ordered": {
        "name": "arm_home_ordered",
        "description": (
            "\"Ordered homing\": home one or more SPECIFIC joints "
            "independently (J1-J9 - J1-J6 are the 6-DOF arm, J7/J8/J9 "
            "are the dig/slide carriage), instead of arm_home's full "
            "sequence. A REAL, physical action that drives each selected "
            "axis to its limit switch - not cosmetic. Each requested "
            "joint is homed ONE AT A TIME, never combined with another "
            "axis in the same move, always in the fixed order "
            "9,7,8,2,1,3,4,5,6 regardless of what order they're listed "
            "in - this guarantees J2 is always homed before J1 when both "
            "are requested, since homing them together risks a physical "
            "collision on this robot while it's set up as a digger. "
            "Prefer arm_home for a full homing pass (faster - batches "
            "axes already confirmed safe together); use this to rehome "
            "one joint whose position looks wrong, or an arbitrary "
            "combination, without disturbing the rest, while still "
            "getting that safety ordering. If the robot is NOT currently "
            "set up as a digger, arm_home_joints is also available and "
            "skips this ordering/splitting - faster, but only use it "
            "when you're sure that collision geometry doesn't apply. "
            "Make sure each selected joint's path to its limit switch is "
            "clear of obstacles/people first. Refused outright unless "
            "operator_confirmed=true."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "joints": {
                    "type": "array",
                    "items": {"type": "integer", "minimum": 1, "maximum": 9},
                    "minItems": 1,
                    "description": "Which joints to home (1-9), any order/combination - duplicates ignored."
                },
                "operator_confirmed": {
                    "type": "boolean",
                    "default": False,
                    "description": (
                        "Must be explicitly true - only set this once a "
                        "human has confirmed the workspace is clear and "
                        "an operator is authorizing this physical move."
                    )
                }
            },
            "required": ["joints"]
        }
    },

    "arm_home_joints": {
        "name": "arm_home_joints",
        "description": (
            "Home a single joint, or any number of joints together "
            "(J1-J9 - J1-J6 are the 6-DOF arm, J7/J8/J9 are the "
            "dig/slide carriage), in ONE combined move - exactly the "
            "set given, no forced order, no splitting. A REAL, physical "
            "action that drives each selected axis to its limit switch - "
            "not cosmetic. USE ONLY WHEN THE ROBOT IS NOT CURRENTLY SET "
            "UP AS A DIGGER: unlike arm_home_ordered, this does NOT guard "
            "against homing J1 and J2 together, which risks a physical "
            "collision when the dig/slide carriage is attached. If "
            "you're not certain of the current setup, or the robot IS "
            "set up for digging, use arm_home_ordered or arm_home "
            "instead. Make sure every selected joint's path to its "
            "limit switch is clear of obstacles/people first. Refused "
            "outright unless operator_confirmed=true."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "joints": {
                    "type": "array",
                    "items": {"type": "integer", "minimum": 1, "maximum": 9},
                    "minItems": 1,
                    "description": "Which joints to home together (1-9), any combination - duplicates ignored."
                },
                "operator_confirmed": {
                    "type": "boolean",
                    "default": False,
                    "description": (
                        "Must be explicitly true - only set this once a "
                        "human has confirmed the workspace is clear and "
                        "an operator is authorizing this physical move."
                    )
                }
            },
            "required": ["joints"]
        }
    },

    "arm_stop": {
        "name": "arm_stop",
        "description": (
            "Send a soft-stop request to the AR4 without waiting for another "
            "arm transaction. Invalidates calibration and cancels an undispatched "
            "relative move. A sent request is not confirmation of physical "
            "standstill; firmware handling can depend on the motion mode. "
            "Use the physical E-stop for urgent physical safety."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "arm_enter_maintenance": {
        "name": "arm_enter_maintenance",
        "description": (
            "Stop the arm and release its Teensy USB connection so the "
            "robot_firmware plugin can flash new firmware onto it. While "
            "engaged, every arm_*/gripper tool (arm_get_pose, "
            "arm_move_joints, arm_home, arm_gripper_open, etc.) is refused "
            "outright - call arm_exit_maintenance to resume. Only call this "
            "as part of a firmware_upload/firmware_verify sequence, not on "
            "its own."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "arm_exit_maintenance": {
        "name": "arm_exit_maintenance",
        "description": (
            "Reconnect the Teensy USB connection and resume accepting "
            "arm_*/gripper tool calls, undoing arm_enter_maintenance."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "arm_gripper_open": {
        "name": "arm_gripper_open",
        "description": "Open the AR4's gripper.",
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "arm_gripper_close": {
        "name": "arm_gripper_close",
        "description": "Close the AR4's gripper.",
        "parameters": {"type": "object", "properties": {}, "required": []}
    },
}

TOOL_SCHEMAS["arm_get_tcp_pose"] = {"name":"arm_get_tcp_pose","description":"Read calibrated TCP in AR4 base frame. No motion.","parameters":{"type":"object","properties":{},"required":[]}}

TOOL_SCHEMAS["arm_get_object_relative_pose"] = {"name":"arm_get_object_relative_pose","description":"Capture fresh stationary wrist RGB-D, request object pixels from configured vision service, calculate object position relative to TCP. Diagnostic only; no motion. Keep arm, platform and carriage stationary.","parameters":{"type":"object","properties":{"object":{"type":"string"}},"required":["object"]}}

TOOL_SCHEMAS["arm_generate_grasp_candidates"] = {"name":"arm_generate_grasp_candidates","description":"Generate unvalidated top-down flange Cartesian poses from measured elongated-object geometry. Never execute these as approved paths.","parameters":{"type":"object","properties":{"center_base_mm":{"type":"array","items":{"type":"number"},"minItems":3,"maxItems":3},"principal_axis_base":{"type":"array","items":{"type":"number"},"minItems":3,"maxItems":3},"axis_ratio":{"type":"number"},"approach_mm":{"type":"number","minimum":20,"maximum":200}},"required":["center_base_mm","principal_axis_base","axis_ratio"]}}


def _operator_schema(name, description, properties, required=()):
    TOOL_SCHEMAS[name] = {"name": name, "description": description,
        "parameters": {"type": "object", "properties": properties,
                       "required": list(required), "additionalProperties": False}}


_SPEED = {"type": "number", "minimum": 1, "maximum": 100, "default": 5,
          "description": "Percent of maximum speed."}
_NAME = {"type": "string", "pattern": "^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$"}
_JOINT = {"type": "integer", "minimum": 1, "maximum": 6}
_DEGREES = {"type": "number", "description": "Absolute joint angle in degrees, not radians."}
_XYZ = {k: {"type": "number", "default": 0, "description": "Signed displacement in mm."}
        for k in ("x", "y", "z")}
_EXECUTE = {"execute": {"type": "boolean", "default": False,
                        "description": "False previews only. True requires an independently approved exact plan and human confirmation."},
            "plan_id": {"type": "string", "description": "Fresh plan ID from preview, for execution only."},
            "operator_confirmed": {"type": "boolean", "default": False,
                "description": "True ONLY after a human reviews the approved path and explicitly authorizes motion now."}}

_operator_schema("arm_move_joint_absolute",
    "Set one J1-J6 to an absolute angle in degrees, holding other axes; requires READY and J1-J9 calibrated. Checks configured joint limits and flags, not collision clearance. No automatic retry or homing.",
    {"joint": _JOINT, "degrees": _DEGREES, "speed": _SPEED}, ("joint", "degrees"))
_operator_schema("arm_save_position",
    "Save the current firmware-reported arm and carriage position persistently. No motion; not a path approval. Names are listed by robot_get_state.",
    {"name": _NAME, "overwrite": {"type": "boolean", "default": False}}, ("name",))
_operator_schema("arm_move_relative_xyz",
    "Preview a signed XYZ millimetre offset in the AR4 base frame, orientation and carriage held. By default NO motion. Execution needs exact fresh plan_id, independent local path validation and explicit human confirmation. Firmware move_j is joint-interpolated, not a straight-line path. Do not create approvals yourself.",
    {**_XYZ, "frame": {"type": "string", "enum": ["base"], "default": "base"},
     "speed": _SPEED, **_EXECUTE})
_operator_schema("arm_move_to_saved_position",
    "Preview a recall of a named joint position. Requires unchanged saved carriage and configuration. By default NO motion. Execute only a fresh independently approved plan_id with explicit human confirmation. Do not create approvals yourself.",
    {"name": _NAME, "speed": _SPEED, **_EXECUTE})
_operator_schema("arm_check_movement",
    "Read-only movement check: kind joint_absolute uses joint/degrees; relative_xyz uses x/y/z in mm; saved_position uses name. Checks endpoint and current state, not collision clearance. Returns a reviewable plan for relative_xyz/saved_position. Never execute a preview as an approved path.",
    {"kind": {"type": "string", "enum": ["joint_absolute", "relative_xyz", "saved_position"]},
     "joint": _JOINT, "degrees": _DEGREES, **_XYZ, "name": _NAME, "speed": _SPEED,
     "frame": {"type": "string", "enum": ["base"], "default": "base"}}, ("kind",))
_operator_schema("platform_check_clearance",
    "Read the existing RealSense depth-only camera zones without RGB capture. Returns blocked/clear/unknown, distances in metres and valid depth fractions. Unknown/stale is not clear. This does not authorize motion or check the robot's swept volume; wrist camera must be in its verified navigation pose.",
    {"clearance_m": {"type": "number", "minimum": 0.25, "maximum": 6, "default": 0.6}})
_operator_schema("robot_get_state",
    "Read consolidated platform, arm controller state, depth clearance, battery freshness, control owner and saved arm position names. Does not open serial ports or move the robot; no live arm angle read.",
    {})
_operator_schema("robot_acquire_control",
    "Acquire the shared cooperative robot action lease. Returns control_token; pass it on protected action calls. No automatic expiry, no stealing. Does not imply physical standstill.",
    {"owner": _NAME}, ("owner",))
_operator_schema("robot_release_control",
    "Release your action lease only after requesting a platform wheel and auxiliary stop and receiving bridge acknowledgement. No release while another protected call is active. Stop acknowledgements are not physical standstill confirmation.",
    {"control_token": {"type": "string"}}, ("control_token",))

_CONTROL_ACTIONS = (
    "platform_drive", "platform_drive_timed", "platform_set_precision", "platform_third_motor",
    "platform_set_third_speed", "mission_create", "mission_start", "mission_resume",
    "mission_start_current_task", "mission_complete_task", "mission_reset", "arm_move_joints",
    "arm_move_joint_relative", "arm_move_cartesian", "arm_move_ext_axes", "arm_initialize",
    "arm_home", "arm_home_ordered", "arm_home_joints", "arm_gripper_open", "arm_gripper_close",
    "arm_move_joint_absolute", "arm_save_position", "arm_move_relative_xyz", "arm_move_to_saved_position")
for _name in _CONTROL_ACTIONS:
    TOOL_SCHEMAS[_name]["parameters"]["properties"]["control_token"] = {
        "type": "string", "description": "Required when a shared action lease is active. Use your own acquired token, never another agent's."}

# Phase 3: task-level tools, with physical prerequisites expressed in each
# tool description. Do not expose an arbitrary execution or shell function.
_LABEL = {"type":"string","minLength":1,"maxLength":100}
_STATIONARY = {"type":"boolean","default":False,"description":"True only after human confirms arm, carriage and base stationary for capture."}
_TOKEN = {"type":"string","description":"Your cooperative control lease token when active."}
_APPROACH = {"type":"number","minimum":20,"maximum":200,"default":80}
_OBSERVE = {"object":_LABEL,"stationary_confirmed":_STATIONARY,"control_token":_TOKEN}
_VEC3 = {"type":"array","minItems":3,"maxItems":3,"items":{"type":"number"}}
_WAYPOINT = {"type":"array","minItems":6,"maxItems":6,"items":{"type":"number"}}
_operator_schema("arm_validate_trajectory","Read-only independent conservative joint-path check of a fresh plan_id against reviewed geometry and complete fresh scene. No approval written. Cartesian IK unsupported; missing configuration blocks validation.",{"plan_id":{"type":"string"}},("plan_id",))
_operator_schema("arm_execute_sequence","Preview 1-20 joint target waypoints, or execute a fresh locally validated single-use sequence only after independent approval and explicit human confirmation. Never retries. No Cartesian steps; keep carriage held.",
    {"waypoints":{"type":"array","minItems":1,"maxItems":20,"items":_WAYPOINT},"speed":_SPEED,**_EXECUTE,"control_token":_TOKEN})
_operator_schema("arm_approach_object","Capture stationary wrist RGB-D, produce pregrasp pose candidates. Preview only; no physical motion, requires hand-eye and vision adapter.",{**_OBSERVE,"approach_mm":_APPROACH},("object",))
_operator_schema("arm_pick_object","Generate candidate approach/grasp/retreat sequence from stationary object observation. Preview only; IK, path, gripper and grasp hardware verification still required.",{**_OBSERVE,"approach_mm":_APPROACH},("object",))
_operator_schema("arm_place_object","Generate placement/retreat preview for TCP target in AR4 base mm. Requires hand-eye/TCP calibration and current arm state; no motion.",{"target_base_mm":_VEC3,"approach_mm":_APPROACH},("target_base_mm",))
_operator_schema("arm_verify_grasp","Capture stationary image and ask configured vision model for held/empty/unknown evidence. Advisory only, never independently verifies grip or authorizes motion.",_OBSERVE,("object",))
_operator_schema("platform_calibrate_motion","Record a previously physically measured timed motor pulse (not self-driving). Forward/back measurement in metres, left/right degrees. Requires explicit operator confirmation; produces unverified rate estimate, not pulse-count calibration.",
    {"direction":{"type":"string","enum":["forward","back","left","right"]},"duration_s":{"type":"number","minimum":0.1,"maximum":5},"measured":{"type":"number","exclusiveMinimum":0},"operator_confirmed":_EXECUTE["operator_confirmed"]},("direction","duration_s","measured"))
_operator_schema("platform_move_distance","Preview signed metric displacement and calibrated time estimate, with map route if available. No motor dispatch; closed-loop localization and metric controller still required.",{"meters":{"type":"number","minimum":-10,"maximum":10}},("meters",))
_operator_schema("platform_rotate_degrees","Preview signed turn and time estimate. Positive left, negative right. No motor dispatch; swept footprint and verified closed-loop rotation required.",{"degrees":{"type":"number","minimum":-360,"maximum":360}},("degrees",))
_operator_schema("platform_navigate_to_location","A* route preview to memorized mapped location. Requires fresh verified map, localization and footprint. Unknown/occupied cells blocked. No execution.",{"name":_LABEL},("name",))
_operator_schema("platform_approach_object","Route preview to standoff from last-known mapped object location, not fresh object verification. No movement.",{"object":_LABEL,"standoff_m":{"type":"number","minimum":0.25,"maximum":5,"default":1}},("object",))
_operator_schema("platform_explore_area","Preview route to nearby conservatively free observation cell near unknown space; never drives into unknown cells or sends motor commands.",{"range_m":{"type":"number","minimum":0.25,"maximum":10,"default":2}})
_operator_schema("robot_remember_location","Persist named location. When verified localizer unavailable, stores symbolic note only, not invented coordinates.",
    {"name":_LABEL,"note":{"type":"string"},"use_current_pose":{"type":"boolean","default":True},"overwrite":{"type":"boolean","default":False}},("name",))
_operator_schema("robot_remember_object","Persist last-known object location and historical report; not current vision verification.",{"object":_LABEL,"location":_LABEL,"note":{"type":"string"}},("object","location"))
_operator_schema("robot_find_object","Find last-known object report; optional fresh stationary RGB-D observation if requested with human confirmation. No motion.",
    {**_OBSERVE,"verify":{"type":"boolean","default":False}},("object",))
_operator_schema("robot_get_local_map","Read summary of fresh verified local occupancy grid. Optionally save named snapshot and include grid. Unknown is not free; no motion.",
    {"save_as":_NAME,"overwrite":{"type":"boolean","default":False},"include_grid":{"type":"boolean","default":False}})
_operator_schema("robot_compare_environment","Compare aligned saved grid snapshot with another snapshot or fresh live grid. Reports known free/occupied changes separately from unknown transitions.",
    {"before":_NAME,"after":_NAME},("before",))
_SKILL_PARAMS={"type":"object","description":"Named parameters only: object/name, verify, stationary_confirmed, approach_mm. No arbitrary tool or shell commands."}
_SKILL={"skill":{"type":"string","enum":["inspect_robot","locate_object","navigate_to_location","pick_object","plant_seedling"]},"parameters":_SKILL_PARAMS}
_operator_schema("robot_list_skills","List registered task-level skills and read-only versus preview mode.",{})
_operator_schema("robot_validate_skill","Check a registered skill's parameters and commissioning requirements; no physical action.",_SKILL,("skill",))
_operator_schema("robot_execute_skill","Run deterministic read-only skill or simulate registered skill steps (default dry_run true). Physical pick/place/navigation/planting skills remain preview-only until independently commissioned.",
    {**_SKILL,"dry_run":{"type":"boolean","default":True},"control_token":_TOKEN},("skill",))
_operator_schema("robot_get_skill_progress","Read persistent skill run status and step results, or list recent runs if run_id omitted.",{"run_id":{"type":"string"}})
_operator_schema("robot_cancel_skill","Request cooperative cancellation before the next read-only/simulated skill step. Does not replace hardware stop.",{"run_id":{"type":"string"}},("run_id",))
_operator_schema("robot_test_skill","Simulate injected failure at every registered skill step to test abort logic. No hardware or model calls.",_SKILL,("skill",))
_operator_schema("robot_learn_from_failure","Analyze recorded faults and non-simulation skill failures; persist evidence and recommendations; no automatic code changes.",{})
_operator_schema("robot_evaluate_performance","Measure recorded simulated and read-only skill runs, timings and completion ratios; no unsupported physical performance estimates.",{})
_operator_schema("robot_suggest_improvement","Prioritize improvements from recorded fault evidence; no automatic code or safety changes.",{})
_operator_schema("robot_compare_models","Run an exact synthetic tool-call benchmark against 1–3 installed Ollama model tags. No tool execution or hardware calls; may take several minutes.",
    {"models":{"type":"array","minItems":1,"maxItems":3,"items":{"type":"string"}}},("models",))

# Phase 4. The local validator owns grants. No general tool-call leaves.
_F4_VECTOR = {"type":"array", "minItems":3,"maxItems":3,"items":{"type":"number"}}
_F4_ID = {"type":"string","pattern":"^[a-f0-9]{32}$"}
_F4_POSE = {"type":"object","additionalProperties":False,"required":["x_m","y_m","yaw_deg"],
            "properties":{key:{"type":"number"} for key in ("x_m","y_m","yaw_deg")}}
_operator_schema("robot_localize","Read verified pose with timestamp and uncertainty, or report why unavailable.",{})
_operator_schema("robot_get_world_state","Read arm, battery, platform, clearance, task, map and localization state.",{})
_operator_schema("platform_goto_pose","Preview a bounded map goal. Execute only by reviewed plan_id with explicit operator confirmation, local grant and control lease. Returns a run_id for progress and cancellation.",
    {"goal":_F4_POSE,"max_speed_mps":{"type":"number","minimum":.01,"maximum":.5},
     "tolerance_m":{"type":"number","minimum":.02,"maximum":.5},**_EXECUTE,"control_token":_TOKEN})
_operator_schema("arm_solve_ik","Read-only flange IK in AR4 base mm, degrees Rx Ry Rz. Solutions do not authorize motion.",
    {"target_base_mm":_F4_VECTOR,"rpy_deg":_F4_VECTOR,
     "seed_joints":{"type":"array","minItems":6,"maxItems":6,"items":{"type":"number"}},
     "tolerance_mm":{"type":"number","minimum":.01,"maximum":5}},("target_base_mm","rpy_deg"))
_operator_schema("arm_move_cartesian_line","Preview sampled flange line, fixed carriage. Execute by plan_id only after independent joint sequence review, explicit human confirmation and fresh scene checks.",
    {"target_base_mm":_F4_VECTOR,"rpy_deg":_F4_VECTOR,"speed":_SPEED,**_EXECUTE,"control_token":_TOKEN})
_operator_schema("robot_auto_approve","Check local operator grant, commissioned inputs, envelope and lease. Does not grant authority or dispatch. Routes rechecked continuously during a run.",
    {"plan_id":_F4_ID,"control_token":_TOKEN},("plan_id","control_token"))
_operator_schema("robot_plan_task","Preview a tree with node=sequence/fallback and children, retry with child and max_attempts 1-3, condition with check or skill with skill and parameters. Physical goto_pose requires goal {x_m,y_m,yaw_deg}.",
    {"goal":{"type":"string","minLength":1,"maxLength":500},"tree":{"type":"object"},"exploration_id":_F4_ID},("goal","tree"))
_operator_schema("robot_execute_task","Dry run simulates leaves and conditions. Live requires operator confirmation. Base motion additionally requires independent task review, lease and enabled local controller.",
    {"task_plan_id":_F4_ID,"dry_run":{"type":"boolean","default":True},
     "operator_confirmed":_EXECUTE["operator_confirmed"],"control_token":_TOKEN},("task_plan_id",))
_operator_schema("robot_get_task_progress","Read task status, evidence and navigation progress. Omit run_id to list recent runs.",{"run_id":_F4_ID})
_operator_schema("robot_cancel_task","Request cancellation, sending a stop for active physical runs. Stop acknowledgment cannot verify standstill.",{"run_id":_F4_ID},("run_id",))

_operator_schema("robot_navigation_readiness","Diagnose native indoor mapping, motion limits, battery, lease and swept depth. Never commands hardware.",{})
_operator_schema("robot_plan_continuous_exploration","Preview one bounded multi-view navigation mission. Auto prefers frontiers then unvisited free viewpoints. No motion. Local AUTHORIZE SURVEY review and robot_execute_task required.",{
    "mode":{"type":"string","enum":["auto","frontier","patrol"],"default":"auto"},
    "range_m":{"type":"number","minimum":0.5,"maximum":5,"default":1.5},
    "max_viewpoints":{"type":"integer","minimum":1,"maximum":20,"default":3}})
from .survey_schemas import TOOLS as SURVEY_TOOLS
TOOL_SCHEMAS.update(SURVEY_TOOLS)
_operator_schema("robot_first_map_readiness","Read first-map commissioning and live sweep blockers. Never grants movement.",{},())
_operator_schema("robot_plan_first_map","Preview a bounded first-map survey on an actively recording unverified new native map. Requires reviewed geometry, lease, parked arm and fresh swept-volume evidence. No motion; local AUTHORIZE FIRST MAP review required.",{},())
_operator_schema("robot_execute_first_map","Execute only an independently reviewed first-map plan with explicit operator confirmation and matching lease. Pi selects bounded depth-cleared pulses and stops on any fault. No existing map required. Does not verify a saved map.",
    {"plan_id":_F4_ID,"operator_confirmed":{"type":"boolean","const":True},"control_token":_TOKEN},("plan_id","operator_confirmed","control_token"))
_operator_schema("robot_get_first_map_progress","Read first-map survey progress and estimated motion observations; not independently calibrated.",{"run_id":_F4_ID},("run_id",))
_operator_schema("robot_cancel_first_map","Cancel matching active first-map survey and request platform stop. No automatic restart.",{"run_id":_F4_ID},("run_id",))
_operator_schema("robot_mapping_status","Read mode, tracking, depth sweep and saved-map availability. A tracking fault never requests mapping.",{},())

for _name in ("robot_mapping_start", "robot_mapping_load", "robot_relocalize"):
    _operator_schema(_name, "Localize on a private copy of the configured saved map. Omit name to use map_id. Requires stopped native PL and confirmed park. Never creates or extends a map.",
        {"name":_NAME, "park_confirmed":{"type":"boolean","const":True},"control_token":_TOKEN},
        ("park_confirmed",))

for _name, _operation in (
    ("robot_mapping_create", "Explicit first survey only. Create an unused map after clean shutdown. commissioning=true records a stationary camera-only database, not a navigation map; requires drives_isolated=true (all actuators physically isolated, arm mechanically secured). Never infer these operator confirmations"),
    ("robot_mapping_extend", "Explicitly extend a closed map after confirmed changes or new coverage needs. Requires verified=false, a backup and a global visual match"),
):
    _operator_schema(_name, _operation + ". Only after the operator requests mapping and confirms the parked camera and stopped platform. Never use as localization recovery.",
        {"name":_NAME, "park_confirmed":{"type":"boolean","const":True},
         "mapping_confirmed":{"type":"boolean","const":True},"control_token":_TOKEN,
         **({"commissioning":{"type":"boolean","description":"Stationary camera-only commissioning; never enables navigation"},
             "drives_isolated":{"type":"boolean","const":True,"description":"Operator confirms all actuators physically isolated and arm secured, only for commissioning"}}
            if _name == "robot_mapping_create" else {})},
        ("name","park_confirmed","mapping_confirmed"))
_operator_schema("robot_mapping_stop","Request clean shutdown of the named native session while stationary. Wait for closure before copying.",
                 {"native_session":_F4_ID,"control_token":_TOKEN},("native_session",))
_operator_schema("robot_mapping_save","Copy a closed native database to a fresh archive name. Never overwrites.",
                 {"name":_NAME,"archive":_NAME,"control_token":_TOKEN},("name","archive"))

_operator_schema("robot_mapping_backup","Back up closed map name to an unused archive name.",
                 {"name":_NAME,"archive":_NAME,"control_token":_TOKEN},("name","archive"))
_operator_schema("robot_mapping_restore","Restore archive to a fresh name. Existing maps are preserved.",
                 {"name":_NAME,"archive":_NAME,"control_token":_TOKEN},("archive","name"))
_operator_schema("robot_mapping_merge","Append the overlapping incoming map to a copy of name. Output must be a new name. Offline and potentially slow.",
                 {"name":_NAME,"incoming":_NAME,"output":_NAME,"control_token":_TOKEN},("name","incoming","output"))
_operator_schema("robot_mapping_sessions","List persisted session IDs, node counts, timestamps and connections in a closed map.",
                 {"name":_NAME},("name",))
_operator_schema("robot_mapping_changes","Compare a session (default latest) with earlier sessions in the same closed map. Estimates only.",
                 {"name":_NAME,"session_id":{"type":"integer","minimum":0}},("name",))


# Phase 4: optional MSI semantic memory, advisory only.
_MEMORY_IMAGE = {"type": "string", "description": "Existing JPEG/PNG color image path from platform_capture_image or robot_log_event; never a new capture or arbitrary file."}
_MEMORY_KIND = {"type": "string", "enum": ["object", "location", "landmark", "experience", "failure"]}
_MEMORY_SEARCH = {"limit": {"type": "integer", "minimum": 1, "maximum": 20, "default": 5},
                  "include_history": {"type": "boolean", "default": False}}
for _name in ("robot_remember_location", "robot_remember_object"):
    TOOL_SCHEMAS[_name]["parameters"]["properties"]["image_path"] = _MEMORY_IMAGE
    TOOL_SCHEMAS[_name]["description"] += " If MSI memory is configured, enqueue this meaningful report; optionally attach an existing color image. No periodic capture."
TOOL_SCHEMAS["robot_find_object"]["parameters"]["properties"]["semantic_search"] = {"type": "boolean", "default": False}
TOOL_SCHEMAS["robot_find_object"]["description"] += " Optional semantic candidates from MSI; if no exact local memory, tries semantic search when configured. Candidates are not verified current locations."
_operator_schema("robot_memory_store", "Queue one meaningful object/location/landmark/experience/failure observation for shared MSI memory; no camera capture or motion. A moved object uses the same explicit identity; distinct instances use different identities.",
    {"kind": _MEMORY_KIND, "name": _LABEL, "identity": _LABEL, "location": _LABEL,
     "note": {"type": "string", "maxLength": 2000}, "image_path": _MEMORY_IMAGE}, ("kind", "name"))
_operator_schema("robot_memory_search", "Search stored text and images by meaning, returning advisory historical matches, not confidence, current visibility or navigation coordinates.",
    {"query": {"type": "string", "minLength": 1, "maxLength": 1000}, "kind": _MEMORY_KIND,
     "location": _LABEL, **_MEMORY_SEARCH}, ("query",))
_operator_schema("robot_memory_recognize_place", "Compare an existing authorized camera image to stored location/landmark images. Candidate matches only, never verified localization or motion.",
    {"image_path": _MEMORY_IMAGE, **_MEMORY_SEARCH}, ("image_path",))
_operator_schema("robot_memory_sync", "Attempt delivery of queued meaningful observations to MSI; retain unacknowledged events on failures.",
    {"limit": {"type": "integer", "minimum": 1, "maximum": 100, "default": 5}})
_operator_schema("robot_memory_stats", "Read local queue and remote memory counts and service availability, no capture or motion.", {})

# Indoor metric motion pilot (metric_motion.py / PL3.7.py bridge). Disabled
# until ROVER_METRIC_FIXED_CAMERA_VERIFIED=1 is set after a human verifies a
# physically fixed, base-facing camera; bounded to <=0.5 m forward per call
# with continuous fresh-clearance re-checks. Reverse and rotation are hard
# -disabled in the controller pending directional sensing/angular odometry.
TOOL_SCHEMAS["robot_get_safe_distance"] = {"name":"robot_get_safe_distance","description":"Read fresh forward depth clearance. Unknown geometry, missing coverage or stale frames returns unsafe; never authorizes reverse or turns.","parameters":{"type":"object","properties":{},"required":[]}}

TOOL_SCHEMAS["robot_calibrate_motion"] = {"name":"robot_calibrate_motion","description":"Start supervised forward pulse-to-meter wall calibration. Operator must actually confirm clear test area and stationary perpendicular wall. Poll robot_verify_movement.","parameters":{"type":"object","properties":{"direction":{"type":"string","enum":["forward"]},"steps":{"type":"integer","minimum":100,"maximum":3000},"operator_confirmed":{"type":"boolean"}},"required":["steps","operator_confirmed"]}}

TOOL_SCHEMAS["robot_move_distance"] = {"name":"robot_move_distance","description":"Start bounded calibrated forward segment; reverse disabled. Poll robot_verify_movement until finished.","parameters":{"type":"object","properties":{"direction":{"type":"string","enum":["forward"]},"distance_m":{"type":"number","exclusiveMinimum":0,"maximum":0.5}},"required":["distance_m"]}}

TOOL_SCHEMAS["robot_rotate_angle"] = {"name":"robot_rotate_angle","description":"Reports unavailable until angular odometry and swept-volume sensing are installed; no movement.","parameters":{"type":"object","properties":{"angle_deg":{"type":"number"}},"required":["angle_deg"]}}

TOOL_SCHEMAS["robot_get_position"] = {"name":"robot_get_position","description":"Reports most recent metric movement and localization availability, not a global pose.","parameters":{"type":"object","properties":{},"required":[]}}

TOOL_SCHEMAS["robot_verify_movement"] = {"name":"robot_verify_movement","description":"Poll latest metric job, commanded pulse counts and wall displacement if available. Not encoder feedback.","parameters":{"type":"object","properties":{},"required":[]}}

# Supervised AR4 pick/place pilot. arm_task_pick/arm_task_place are distinct
# from the earlier preview-only arm_pick_object/arm_place_object below (Phase
# 3 task tools) - these begin a real staged, approval-gated execution task.
TOOL_SCHEMAS["arm_detect_objects"] = {"name":"arm_detect_objects","description":"Detect one uniquely described object in a fresh RGB-D image; returns mask-derived geometry. No motion.","parameters":{"type":"object","properties":{"object":{"type":"string"}},"required":["object"]}}

TOOL_SCHEMAS["arm_locate_object"] = {"name":"arm_locate_object","description":"Locate one object relative to calibrated flange and base. No motion.","parameters":{"type":"object","properties":{"object":{"type":"string"}},"required":["object"]}}

TOOL_SCHEMAS["arm_plan_grasp"] = {"name":"arm_plan_grasp","description":"Compute unvalidated grasp candidates for a locally taught object profile. No motion.","parameters":{"type":"object","properties":{"object":{"type":"string"}},"required":["object"]}}

TOOL_SCHEMAS["arm_task_pick"] = {"name":"arm_task_pick","description":"Prepare supervised staged pickup, no immediate motion. Requires local approval for each stage.","parameters":{"type":"object","properties":{"object":{"type":"string"},"candidate_index":{"type":"integer","minimum":0,"maximum":1}},"required":["object"]}}

TOOL_SCHEMAS["arm_task_place"] = {"name":"arm_task_place","description":"Prepare supervised staged placement of physically held object at named taught location. No immediate motion.","parameters":{"type":"object","properties":{"object":{"type":"string"},"placement":{"type":"string"}},"required":["object","placement"]}}

TOOL_SCHEMAS["arm_pick_and_place"] = {"name":"arm_pick_and_place","description":"Prepare supervised staged pickup and taught placement. No immediate motion.","parameters":{"type":"object","properties":{"object":{"type":"string"},"placement":{"type":"string"},"candidate_index":{"type":"integer","minimum":0,"maximum":1}},"required":["object","placement"]}}

TOOL_SCHEMAS["arm_task_step"] = {"name":"arm_task_step","description":"Run exactly one locally approved stage; never forge operator approval. Poll task status.","parameters":{"type":"object","properties":{"task_id":{"type":"string"}},"required":["task_id"]}}

TOOL_SCHEMAS["arm_get_task_status"] = {"name":"arm_get_task_status","description":"Read persistent task progress; interrupted jobs never auto-resume.","parameters":{"type":"object","properties":{},"required":[]}}

TOOL_SCHEMAS["arm_task_cancel"] = {"name":"arm_task_cancel","description":"Cancel task and send stop to platform and arm; inspect held object manually.","parameters":{"type":"object","properties":{},"required":[]}}



TOOL_SCHEMAS["rtk_detour_assist"] = {
    "name":"rtk_detour_assist",
    "description":(
        "Ask the local controller to STOP and replan an active, locally commissioned "
        "RTK detour. Read platform_get_status first and copy rtk_mission mission_id, "
        "run_id, current_index and event_seq exactly. Only when agent_assist_available "
        "is true. preferred_side is an advisory bias (left/right relative to goal "
        "or auto); the controller validates all safety limits. No direct drive, no "
        "new goal, no restart from HOLD. Accepted is not proof of motion/arrival."
    ),
    "parameters":{"type":"object","properties":{
        "mission_id":{"type":"string"},"run_id":{"type":"string"},
        "current_index":{"type":"integer","minimum":0},
        "event_seq":{"type":"integer","minimum":1},
        "preferred_side":{"type":"string","enum":["auto","left","right"]}
    },"required":["mission_id","run_id","current_index","event_seq","preferred_side"],
       "additionalProperties":False}
}


# GPS mission lifecycle extension. Legacy action callers retain their old
# fields; managed RTK agents always use the scoped identity arguments.
_MISSION_ID = {"type":"string","description":"Exact mission_id from fresh mission_get_progress."}
TOOL_SCHEMAS["mission_create"]["description"] = (
    "Save a validated mission without motion. RTK agents must read mission_get_progress "
    "and pass expected_mission_id (null if no mission). Submit 1..20 goto tasks, each "
    "with id,type=goto,lat,lon,radius_m. Do not replace a saved pending/running/paused mission."
)
TOOL_SCHEMAS["mission_create"]["parameters"]["properties"]["expected_mission_id"] = {
    "type":["string","null"],"description":"Current mission_id from fresh progress, null for a deleted mission."}
for _name in ("mission_start","mission_pause","mission_resume","mission_cancel"):
    TOOL_SCHEMAS[_name]["parameters"]["properties"]["mission_id"] = dict(_MISSION_ID)
TOOL_SCHEMAS["mission_start"]["description"] = (
    "Activate exact GPS mission_id only after the local UI issues one-use START authorization. "
    "Uses commissioned RTK executor. No grant or lost interlock means error. Legacy calls without "
    "mission_id change logical state only outside dedicated RTK mode."
)
TOOL_SCHEMAS["mission_resume"]["description"] = (
    "Resume the exact paused GPS mission_id from its saved unfinished waypoint after fresh local "
    "one-use RESUME authorization. Never automatically restart a fault or skip a waypoint."
)
TOOL_SCHEMAS["mission_pause"]["description"] = "Pause and stop the current mission; supply exact mission_id. Preserves all completed tasks and progress."
TOOL_SCHEMAS["mission_cancel"]["description"] = "Cancel and stop the exact mission_id permanently; retains the record until explicit deletion."
TOOL_SCHEMAS["mission_delete"] = {
    "name":"mission_delete",
    "description":"After explicit user request, delete the exact stopped saved mission and clear all current route/progress. Not a reset. Refuses moving/running missions. Does not erase unrelated history.",
    "parameters":{"type":"object","properties":{"mission_id":dict(_MISSION_ID),
        "confirm_delete":{"type":"boolean","const":True},
        "control_token":{"type":"string","description":"Own token only if a shared lease requires one."}},
        "required":["mission_id","confirm_delete"],"additionalProperties":False}
}

# RTK administrative cancellation v1
TOOL_SCHEMAS["mission_cancel"]["description"] = (
    "Administrative cancellation of an exact stopped GPS mission_id; ask Robot Operator to pause first. "
    "Refuses running or moving missions. Retains saved record until explicit deletion. "
    "Requires fresh mission_id. Legacy bridge cancellation outside dedicated RTK mode is separate."
)
TOOL_SCHEMAS["mission_cancel"]["parameters"]["required"] = ["mission_id"]
