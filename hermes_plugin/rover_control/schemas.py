# schemas.py - one JSON-schema dict per tool. The "description" fields are
# what the LLM actually reads to decide when to call each tool - kept
# specific about what each one does and does NOT do (bounded pulse,
# read-only, etc.) rather than generic, since that's exactly the kind of
# detail that prevents a tool being mis-used.

TOOL_SCHEMAS = {

    "platform_get_status": {
        "name": "platform_get_status",
        "description": (
            "Read AUTO/MANUAL mode, precision, last drive command and GPS fix; no motion or obstacle "
            "distances."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "platform_get_gps": {
        "name": "platform_get_gps",
        "description": (
            "Read latest UM982 data and ages if configured. Raw GPS cannot authorize motion; use "
            "robot_localize for fused pose."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "platform_drive": {
        "name": "platform_drive",
        "description": (
            "MANUAL-only wheel pulse, bridge-capped at 5 s then auto-stop. Another call before expiry "
            "applies direction immediately and replaces the deadline from now, never adds duration. "
            "Obstacles or platform_stop interrupt. For total moves over 5 s call platform_drive_timed ONCE; "
            "do not chain pulses or sum overlapping times."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "direction": {"type": "string", "enum": ["forward", "back", "left", "right"]},
                "duration_s": {"type": "number", "minimum": 0.1, "maximum": 5.0,
                               "description": "Pulse seconds, max 5; renew deadline before expiry."}
            },
            "required": ["direction"]
        }
    },

    "platform_drive_timed": {
        "name": "platform_drive_timed",
        "description": (
            "MANUAL-only continuous drive up to 18 s in one call. Local controller renews pulses against "
            "one absolute deadline, independent of AI latency. Obstacles, platform_stop/robot_stop, mode "
            "changes or maintenance stop the request permanently; never auto-resumes. A new call replaces "
            "the current move. Use instead of chaining platform_drive."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "direction": {"type": "string", "enum": ["forward", "back", "left", "right"]},
                "duration_s": {"type": "number", "minimum": 0.1, "maximum": 18.0,
                               "description": "Total continuous seconds, max 18; one absolute deadline."}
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
            "Only during firmware_upload/firmware_verify: stop platform, release base Arduino USB and "
            "reject drive/stop/third_motor/precision calls until platform_exit_maintenance."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "platform_exit_maintenance": {
        "name": "platform_exit_maintenance",
        "description": (
            "Undo platform_enter_maintenance: reconnect base Arduino USB; re-enable "
            "drive/stop/third_motor/precision calls."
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
            "Pulse digger auger, bridge-capped at 5 s. Not continuous; repeat to keep running with a "
            "separate timer, unlike platform_drive deadline renewal."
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
            "Capture wrist RealSense RGB-D files; no motion. Returns capture_id, "
            "color_image_path and false-color depth_image_path. Use color image for vision pixels, then "
            "platform_get_depth with the SAME capture_id. Recapture if expired (a few minutes)."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "platform_get_depth": {
        "name": "platform_get_depth",
        "description": (
            "Read distance in metres at color pixel (x,y) from the exact platform_capture_image capture_id. "
            "Rejects expired/unknown capture or invalid depth."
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
            "Describe via remote Moondream/Ollama (not Pi). Omit image_path for fresh color capture; "
            "otherwise use a specific saved color_image_path or false-color depth_image_path (model "
            "warned). Optional question; fails on evicted file or unavailable server. Recapture if expired."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "image_path": {
                    "type": "string",
                    "description": "Prior capture color_image_path/depth_image_path. Omit for fresh color image."
                },
                "question": {
                    "type": "string",
                    "description": "Omit for generic scene description."
                }
            },
            "required": []
        }
    },

    "mission_create": {
        "name": "mission_create",
        "description": (
            "Create mission from tasks matching mission.json: id/type; goto uses lat/lon/radius_m, action "
            "uses steps. Disk file unchanged. Sets not_started; call mission_start."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "tasks": {
                    "type": "array",
                    "items": {"type": "object"},
                    "minItems": 1,
                    "description": "Task objects matching mission.json mission array."
                }
            },
            "required": ["tasks"]
        }
    },

    "mission_start": {
        "name": "mission_start",
        "description": (
            "Set mission running; required for mission_start_current_task and mission_complete_task. "
            "Cancelled/completed missions require create or reset first."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "mission_pause": {
        "name": "mission_pause",
        "description": (
            "Pause running mission and stop platform; rejects task start/completion while paused. Requires "
            "running state."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "mission_resume": {
        "name": "mission_resume",
        "description": (
            "Resume paused mission as running; does NOT restart motion. Explicit next task or move "
            "required."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "mission_cancel": {
        "name": "mission_cancel",
        "description": (
            "Cancel mission permanently and stop platform. Cannot resume; use mission_create or "
            "mission_reset."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "mission_get_progress": {
        "name": "mission_get_progress",
        "description": (
            "Read mission status, current task definition/status, done/failed counts and all task statuses."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "mission_start_current_task": {
        "name": "mission_start_current_task",
        "description": "Mark current task in_progress; idempotent. Requires running mission (mission_start).",
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "mission_complete_task": {
        "name": "mission_complete_task",
        "description": (
            "Requires running mission. Mark current task done/failed/skipped; advance or complete mission. "
            "Logs robot_log_event as mission:<task_id>; optional capture_id archives evidence. No automatic "
            "retry on failure."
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
        "description": "Reload mission.json and reset ALL tasks to pending; restarts from scratch, never resumes.",
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "robot_log_event": {
        "name": "robot_log_event",
        "description": (
            "Permanently log significant task outcome/event, not routine status. Optional recent "
            "platform_capture_image capture_id archives images; expired ID still logs text. Omit ID for "
            "text-only."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "task": {"type": "string", "description": "Event/task name, e.g. seedling_grab."},
                "outcome": {"type": "string", "enum": ["success", "failure", "info"]},
                "notes": {"type": "string", "description": "Free-text detail."},
                "capture_id": {"type": "string", "description": "Recent capture_id to archive images."}
            },
            "required": ["task", "outcome"]
        }
    },

    "robot_stop": {
        "name": "robot_stop",
        "description": (
            "Immediately request stop of platform wheels, third motor and AR4 (use subsystem stop only if "
            "others should continue). Invalidates arm calibration. Stop request is NOT physical standstill "
            "confirmation."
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
            "Move absolute J1-J6 angles in degrees. Requires READY after arm_initialize (ARM_NOT_CALIBRATED "
            "otherwise) and calibrated J1-J6 (AXES_NOT_CALIBRATED otherwise). Reject, never clamp, "
            "out-of-limit angles. Check arm_get_status/joints before moving if unsure."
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
            "Move one J1-J6 by signed degrees (not radians); read live angle, hold other joints/external "
            "axes; don't compute absolute target. Requires READY/calibrated J1-J9, valid feedback, no "
            "faults; checks limits. Default 5% speed. No collision planning, homing, fault clearing or "
            "retry. Open-loop steps estimate position; clear workspace required."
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
            "Move absolute AR4 pose [x,y,z,rx,ry,rz] in mm/degrees via joint interpolation and firmware IK. "
            "Requires READY (ARM_NOT_CALIBRATED otherwise) and calibrated J1-J6 (AXES_NOT_CALIBRATED "
            "otherwise). Only loose reach check; firmware rejects unreachable pose."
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
            "Read J7/J8/J9 dig/slide carriage positions: 0=home switch, configured axisLimPos=fully "
            "extended; not raw motor steps or mm."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "arm_move_ext_axes": {
        "name": "arm_move_ext_axes",
        "description": (
            "Move absolute J7/J8/J9 independent of J1-J6; omitted axes hold live position. Requires READY "
            "and calibrated J7/J8/J9 even if movement_allowed (ARM_NOT_CALIBRATED/AXES_NOT_CALIBRATED "
            "otherwise). Reject, never clamp, outside [0,axisLimPos]; saved bounds are unverified, firmware "
            "switches guard. Units as arm_get_ext_axes. Default 25%; operator-approved speed and path only. "
            "Timeout/unconfirmed completion: inspect, never retry or auto-home."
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
            "Read controller connection, last hello() firmware, movement_allowed, calibrated axes and "
            "connected live joints/ext_axes/pose. Check before motion; if not allowed, use arm_initialize. "
            "Controller-tracked, not cached agent history."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "arm_initialize": {
        "name": "arm_initialize",
        "description": (
            "Required before AR4 motion. After verified standstill, first call with "
            "operator_confirmed=false (default): connect, validate firmware model/version/Configured, load "
            "calibration, configure external axes and check J1-J6 switches; no motion. Only after fresh "
            "human confirmation of clear workspace and stationary platform call again with true for "
            "physical switch homing (J9, J7+J8, J2, J1+J3, J4+J5, J6; may take minutes). READY required; "
            "check arm_get_status. Disconnect, maintenance, physical E-stop or failed move invalidate "
            "calibration. After failure/timeout stop and inspect; never auto-retry or home."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "operator_confirmed": {
                    "type": "boolean",
                    "default": False,
                    "description": (
                        "True enables physical calibration only after explicit human confirmation of clear "
                        "workspace and stationary platform."
                    )
                },
                "include_ext_axes": {
                    "type": "boolean",
                    "default": True,
                    "description": (
                        "False=config/calibrate J1-J6 only; skip J7/J8/J9 carriage."
                    )
                }
            },
            "required": []
        }
    },

    "arm_home": {
        "name": "arm_home",
        "description": (
            "Physical full calibration to limit switches, minutes: J9, J7+J8, J2 before J1, then "
            "J1+J3, J4+J5, J6. Required after power cycle or suspect positions before trusting absolute "
            "readings/moves (step counts, no absolute sensors). Clear every path of people/obstacles; "
            "operator_confirmed=true only after human authorization."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "operator_confirmed": {
                    "type": "boolean",
                    "default": False,
                    "description": (
                        "True only after human confirms clear workspace and authorizes this physical move."
                    )
                },
                "include_ext_axes": {
                    "type": "boolean",
                    "default": True,
                    "description": (
                        "False=home J1-J6 only; skip J9/J7/J8 carriage."
                    )
                }
            },
            "required": []
        }
    },

    "arm_home_ordered": {
        "name": "arm_home_ordered",
        "description": (
            "Physically home selected J1-J9 separately, one axis at a time, fixed order 9,7,8,2,1,3,4,5,6 "
            "(J2 before J1 avoids digger collision). Prefer arm_home for full pass; use ordered for suspect "
            "individual/combined axes without disturbing others. arm_home_joints skips ordering/splitting "
            "and is only for confirmed non-digger setup. Clear every selected path of people/obstacles; "
            "requires explicit human authorization, operator_confirmed=true."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "joints": {
                    "type": "array",
                    "items": {"type": "integer", "minimum": 1, "maximum": 9},
                    "minItems": 1,
                    "description": "Joints 1-9, any input order; duplicates ignored."
                },
                "operator_confirmed": {
                    "type": "boolean",
                    "default": False,
                    "description": (
                        "True only after human confirms clear workspace and authorizes this physical move."
                    )
                }
            },
            "required": ["joints"]
        }
    },

    "arm_home_joints": {
        "name": "arm_home_joints",
        "description": (
            "Physically home selected J1-J9 together in one move, no order/splitting. ONLY for confirmed "
            "non-digger setup: J1+J2 together risks carriage collision. If digger or uncertain use "
            "arm_home_ordered/arm_home. Clear every selected path of obstacles/people; requires explicit "
            "human authorization, operator_confirmed=true."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "joints": {
                    "type": "array",
                    "items": {"type": "integer", "minimum": 1, "maximum": 9},
                    "minItems": 1,
                    "description": "Joints 1-9 to home together; duplicates ignored."
                },
                "operator_confirmed": {
                    "type": "boolean",
                    "default": False,
                    "description": (
                        "True only after human confirms clear workspace and authorizes this physical move."
                    )
                }
            },
            "required": ["joints"]
        }
    },

    "arm_stop": {
        "name": "arm_stop",
        "description": (
            "Soft-stop AR4 without waiting for another transaction; invalidates calibration, cancels "
            "undispatched relative move. Firmware mode affects stop; request is NOT standstill "
            "confirmation. Use physical E-stop for urgent safety."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "arm_enter_maintenance": {
        "name": "arm_enter_maintenance",
        "description": (
            "Only during firmware_upload/firmware_verify: stop arm, release Teensy USB; reject all "
            "arm/gripper tools until arm_exit_maintenance."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "arm_exit_maintenance": {
        "name": "arm_exit_maintenance",
        "description": (
            "Undo arm_enter_maintenance: reconnect Teensy USB and re-enable arm/gripper calls."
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

TOOL_SCHEMAS["arm_get_object_relative_pose"] = {"name":"arm_get_object_relative_pose","description":"Diagnostic only, no motion: capture fresh wrist RGB-D, get object pixels via vision, calculate TCP-relative position. Keep arm, base and carriage stationary.","parameters":{"type":"object","properties":{"object":{"type":"string"}},"required":["object"]}}

TOOL_SCHEMAS["arm_generate_grasp_candidates"] = {"name":"arm_generate_grasp_candidates","description":"Generate unvalidated top-down flange poses from measured elongated-object geometry; never execute as approved paths.","parameters":{"type":"object","properties":{"center_base_mm":{"type":"array","items":{"type":"number"},"minItems":3,"maxItems":3},"principal_axis_base":{"type":"array","items":{"type":"number"},"minItems":3,"maxItems":3},"axis_ratio":{"type":"number"},"approach_mm":{"type":"number","minimum":20,"maximum":200}},"required":["center_base_mm","principal_axis_base","axis_ratio"]}}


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
                        "description": "False=preview; true needs exact independently approved plan and human confirmation."},
            "plan_id": {"type": "string", "description": "Fresh preview plan ID, execution only."},
            "operator_confirmed": {"type": "boolean", "default": False,
                "description": "True only after human reviews approved path and authorizes motion now."}}

_operator_schema("arm_move_joint_absolute",
    "Set one J1-J6 to absolute degrees, other axes held. Requires READY, calibrated J1-J9; checks limits/flags, not collisions. No auto-retry or homing.",
    {"joint": _JOINT, "degrees": _DEGREES, "speed": _SPEED}, ("joint", "degrees"))
_operator_schema("arm_save_position",
    "Save firmware-reported arm/carriage position; no motion or path approval. Names via robot_get_state.",
    {"name": _NAME, "overwrite": {"type": "boolean", "default": False}}, ("name",))
_operator_schema("arm_move_relative_xyz",
    "Preview signed base-frame XYZ offset (mm), orientation/carriage held. No motion by default. Execute fresh exact plan_id only after independent local path validation and human confirmation; never self-approve. Firmware move_j is joint-interpolated, not linear.",
    {**_XYZ, "frame": {"type": "string", "enum": ["base"], "default": "base"},
     "speed": _SPEED, **_EXECUTE})
_operator_schema("arm_move_to_saved_position",
    "Preview saved joint position; carriage/config must match. No motion by default. Execute fresh independently approved plan_id only with human confirmation; never self-approve.",
    {"name": _NAME, "speed": _SPEED, **_EXECUTE})
_operator_schema("arm_check_movement",
    "Read-only endpoint/state check, not collision clearance. joint_absolute: joint/degrees; relative_xyz: x/y/z mm; saved_position: name. Reviewable plan for relative_xyz/saved_position, never execution approval.",
    {"kind": {"type": "string", "enum": ["joint_absolute", "relative_xyz", "saved_position"]},
     "joint": _JOINT, "degrees": _DEGREES, **_XYZ, "name": _NAME, "speed": _SPEED,
     "frame": {"type": "string", "enum": ["base"], "default": "base"}}, ("kind",))
_operator_schema("platform_check_clearance",
    "Read depth-only zones (no RGB): blocked/clear/unknown, distances (m), valid fractions. Unknown/stale not clear; no motion authorization or swept-volume check. Requires verified navigation wrist pose.",
    {"clearance_m": {"type": "number", "minimum": 0.25, "maximum": 6, "default": 0.6}})
_operator_schema("robot_get_state",
    "Read platform, arm state, depth, battery freshness, lease owner, saved arm positions. No serial open, live arm angles or motion.",
    {})
_operator_schema("robot_acquire_control",
    "Acquire cooperative action lease, return control_token for protected calls. No auto-expiry or stealing; not physical standstill proof.",
    {"owner": _NAME}, ("owner",))
_operator_schema("robot_release_control",
    "Release own lease only after requesting wheel/aux stop and receiving bridge ACK. No active protected call. ACK does not prove standstill.",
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
        "type": "string", "description": "Active lease requires your own acquired token; never another agent's."}

# Phase 3: task-level tools, with physical prerequisites expressed in each
# tool description. Do not expose an arbitrary execution or shell function.
_LABEL = {"type":"string","minLength":1,"maxLength":100}
_STATIONARY = {"type":"boolean","default":False,"description":"True only after human confirms arm/carriage/base stationary."}
_TOKEN = {"type":"string","description":"Own active control lease token."}
_APPROACH = {"type":"number","minimum":20,"maximum":200,"default":80}
_OBSERVE = {"object":_LABEL,"stationary_confirmed":_STATIONARY,"control_token":_TOKEN}
_VEC3 = {"type":"array","minItems":3,"maxItems":3,"items":{"type":"number"}}
_WAYPOINT = {"type":"array","minItems":6,"maxItems":6,"items":{"type":"number"}}
_operator_schema("arm_validate_trajectory","Read-only conservative joint-path check of fresh plan_id using reviewed geometry and complete fresh scene. No approval; no Cartesian IK; missing config blocks check.",{"plan_id":{"type":"string"}},("plan_id",))
_operator_schema("arm_execute_sequence","Preview 1-20 joint waypoints; execute fresh locally validated single-use sequence only with independent approval and human confirmation. No retry or Cartesian steps; hold carriage.",
    {"waypoints":{"type":"array","minItems":1,"maxItems":20,"items":_WAYPOINT},"speed":_SPEED,**_EXECUTE,"control_token":_TOKEN})
_operator_schema("arm_approach_object","Preview pregrasp poses from stationary wrist RGB-D; requires hand-eye and vision adapter. No motion.",{**_OBSERVE,"approach_mm":_APPROACH},("object",))
_operator_schema("arm_pick_object","Preview approach/grasp/retreat from stationary object observation. No motion; IK, path, gripper and grasp hardware verification still required.",{**_OBSERVE,"approach_mm":_APPROACH},("object",))
_operator_schema("arm_place_object","Preview placement/retreat for TCP target (AR4 base mm); requires hand-eye/TCP calibration and current arm state. No motion.",{"target_base_mm":_VEC3,"approach_mm":_APPROACH},("target_base_mm",))
_operator_schema("arm_verify_grasp","Stationary vision evidence of held/empty/unknown; advisory only, no independent grip verification or movement authority.",_OBSERVE,("object",))
_operator_schema("platform_calibrate_motion","Record physically measured timed pulse (no dispatch): forward/back metres, left/right degrees. Operator confirmation required. Unverified rate estimate, not pulse-count calibration.",
    {"direction":{"type":"string","enum":["forward","back","left","right"]},"duration_s":{"type":"number","minimum":0.1,"maximum":5},"measured":{"type":"number","exclusiveMinimum":0},"operator_confirmed":_EXECUTE["operator_confirmed"]},("direction","duration_s","measured"))
_operator_schema("platform_move_distance","Preview signed metric displacement, calibrated time and available map route. No dispatch; verified closed-loop localization/metric controller required.",{"meters":{"type":"number","minimum":-10,"maximum":10}},("meters",))
_operator_schema("platform_rotate_degrees","Preview signed turn/time: positive left, negative right. No dispatch; swept footprint and verified closed-loop rotation required.",{"degrees":{"type":"number","minimum":-360,"maximum":360}},("degrees",))
_operator_schema("platform_navigate_to_location","A* route preview to memorized mapped location; requires fresh verified map/pose/footprint. Unknown/occupied blocked. No execution.",{"name":_LABEL},("name",))
_operator_schema("platform_approach_object","Preview route to standoff from last-known mapped object; no fresh verification or motion.",{"object":_LABEL,"standoff_m":{"type":"number","minimum":0.25,"maximum":5,"default":1}},("object",))
_operator_schema("platform_explore_area","Preview route to conservative free observation cell near unknown space; never enters unknown or dispatches motion.",{"range_m":{"type":"number","minimum":0.25,"maximum":10,"default":2}})
_operator_schema("robot_remember_location","Persist named location. When verified localizer unavailable, stores symbolic note only, not invented coordinates.",
    {"name":_LABEL,"note":{"type":"string"},"use_current_pose":{"type":"boolean","default":True},"overwrite":{"type":"boolean","default":False}},("name",))
_operator_schema("robot_remember_object","Persist last-known object location and historical report; not current vision verification.",{"object":_LABEL,"location":_LABEL,"note":{"type":"string"}},("object","location"))
_operator_schema("robot_find_object","Find last-known object report; optional fresh stationary RGB-D observation if requested with human confirmation. No motion.",
    {**_OBSERVE,"verify":{"type":"boolean","default":False}},("object",))
_operator_schema("robot_get_local_map","Read fresh verified occupancy grid summary; optionally save snapshot/include grid. Unknown not free; no motion.",
    {"save_as":_NAME,"overwrite":{"type":"boolean","default":False},"include_grid":{"type":"boolean","default":False}})
_operator_schema("robot_compare_environment","Compare aligned saved grid snapshot with another snapshot or fresh live grid. Reports known free/occupied changes separately from unknown transitions.",
    {"before":_NAME,"after":_NAME},("before",))
_SKILL_PARAMS={"type":"object","description":"Named args only: object/name, verify, stationary_confirmed, approach_mm. No arbitrary tool/shell calls."}
_SKILL={"skill":{"type":"string","enum":["inspect_robot","locate_object","navigate_to_location","pick_object","plant_seedling"]},"parameters":_SKILL_PARAMS}
_operator_schema("robot_list_skills","List registered task-level skills and read-only versus preview mode.",{})
_operator_schema("robot_validate_skill","Check a registered skill's parameters and commissioning requirements; no physical action.",_SKILL,("skill",))
_operator_schema("robot_execute_skill","Run deterministic read-only skill or simulate steps (dry_run default true). Physical pick/place/navigation/planting preview-only until independently commissioned.",
    {**_SKILL,"dry_run":{"type":"boolean","default":True},"control_token":_TOKEN},("skill",))
_operator_schema("robot_get_skill_progress","Read persistent skill run status and step results, or list recent runs if run_id omitted.",{"run_id":{"type":"string"}})
_operator_schema("robot_cancel_skill","Request cooperative cancellation before the next read-only/simulated skill step. Does not replace hardware stop.",{"run_id":{"type":"string"}},("run_id",))
_operator_schema("robot_test_skill","Simulate injected failure at every registered skill step to test abort logic. No hardware or model calls.",_SKILL,("skill",))
_operator_schema("robot_learn_from_failure","Analyze recorded faults and non-simulation skill failures; persist evidence and recommendations; no automatic code changes.",{})
_operator_schema("robot_evaluate_performance","Measure recorded simulated and read-only skill runs, timings and completion ratios; no unsupported physical performance estimates.",{})
_operator_schema("robot_suggest_improvement","Prioritize improvements from recorded fault evidence; no automatic code or safety changes.",{})
_operator_schema("robot_compare_models","Benchmark exact synthetic tool calls for 1-3 Ollama tags; no tool/hardware execution. May take minutes.",
    {"models":{"type":"array","minItems":1,"maxItems":3,"items":{"type":"string"}}},("models",))

# Phase 4. The local validator owns grants. No general tool-call leaves.
_F4_VECTOR = {"type":"array", "minItems":3,"maxItems":3,"items":{"type":"number"}}
_F4_ID = {"type":"string","pattern":"^[a-f0-9]{32}$"}
_F4_POSE = {"type":"object","additionalProperties":False,"required":["x_m","y_m","yaw_deg"],
            "properties":{key:{"type":"number"} for key in ("x_m","y_m","yaw_deg")}}
_operator_schema("robot_localize","Read verified pose with timestamp and uncertainty, or report why unavailable.",{})
_operator_schema("robot_get_world_state","Read arm, battery, platform, clearance, task, map and localization state.",{})
_operator_schema("platform_goto_pose","Preview bounded map goal; execute reviewed plan_id only with human confirmation, local grant and lease. Returns run_id for progress/cancel.",
    {"goal":_F4_POSE,"max_speed_mps":{"type":"number","minimum":.01,"maximum":.5},
     "tolerance_m":{"type":"number","minimum":.02,"maximum":.5},**_EXECUTE,"control_token":_TOKEN})
_operator_schema("arm_solve_ik","Read-only flange IK in AR4 base mm, degrees Rx Ry Rz. Solutions do not authorize motion.",
    {"target_base_mm":_F4_VECTOR,"rpy_deg":_F4_VECTOR,
     "seed_joints":{"type":"array","minItems":6,"maxItems":6,"items":{"type":"number"}},
     "tolerance_mm":{"type":"number","minimum":.01,"maximum":5}},("target_base_mm","rpy_deg"))
_operator_schema("arm_move_cartesian_line","Preview sampled flange line, carriage fixed. Execute plan_id only with independent joint-path review, human confirmation and fresh scene checks.",
    {"target_base_mm":_F4_VECTOR,"rpy_deg":_F4_VECTOR,"speed":_SPEED,**_EXECUTE,"control_token":_TOKEN})
_operator_schema("robot_auto_approve","Check local operator grant, commissioned inputs, envelope and lease; no authority grant or dispatch. Recheck routes continuously.",
    {"plan_id":_F4_ID,"control_token":_TOKEN},("plan_id","control_token"))
_operator_schema("robot_plan_task","Preview a tree with node=sequence/fallback and children, retry with child and max_attempts 1-3, condition with check or skill with skill and parameters. Physical goto_pose requires goal {x_m,y_m,yaw_deg}.",
    {"goal":{"type":"string","minLength":1,"maxLength":500},"tree":{"type":"object"},"exploration_id":_F4_ID},("goal","tree"))
_operator_schema("robot_execute_task","Dry-run simulates leaves/conditions; live needs human confirmation. Base motion also needs independent task review, lease and enabled local controller.",
    {"task_plan_id":_F4_ID,"dry_run":{"type":"boolean","default":True},
     "operator_confirmed":_EXECUTE["operator_confirmed"],"control_token":_TOKEN},("task_plan_id",))
_operator_schema("robot_get_task_progress","Read task status, evidence and navigation progress. Omit run_id to list recent runs.",{"run_id":_F4_ID})
_operator_schema("robot_cancel_task","Request cancellation, sending a stop for active physical runs. Stop acknowledgment cannot verify standstill.",{"run_id":_F4_ID},("run_id",))

_operator_schema("robot_navigation_readiness","Diagnose native indoor mapping, motion limits, battery, lease and swept depth. Never commands hardware.",{})
_operator_schema("robot_plan_continuous_exploration","Preview bounded multi-view mission: auto prefers frontiers then unvisited free views. No motion; requires local AUTHORIZE SURVEY review and robot_execute_task.",{
    "mode":{"type":"string","enum":["auto","frontier","patrol"],"default":"auto"},
    "range_m":{"type":"number","minimum":0.5,"maximum":5,"default":1.5},
    "max_viewpoints":{"type":"integer","minimum":1,"maximum":20,"default":3}})
from .survey_schemas import TOOLS as SURVEY_TOOLS
TOOL_SCHEMAS.update(SURVEY_TOOLS)
_operator_schema("robot_first_map_readiness","Read first-map commissioning and live sweep blockers. Never grants movement.",{},())
_operator_schema("robot_plan_first_map","Preview bounded first survey on active unverified native map. Reviewed geometry, lease, parked arm, fresh swept-volume evidence required. No motion; local AUTHORIZE FIRST MAP review required.",{},())
_operator_schema("robot_execute_first_map","Execute independently reviewed first-map plan only with human confirmation and matching lease. Pi uses bounded depth-cleared pulses; stops on any fault. No prior map required; does not verify saved map.",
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
_MEMORY_IMAGE = {"type": "string", "description": "Existing color JPEG/PNG from platform_capture_image or robot_log_event; never new capture/arbitrary file."}
_MEMORY_KIND = {"type": "string", "enum": ["object", "location", "landmark", "experience", "failure"]}
_MEMORY_SEARCH = {"limit": {"type": "integer", "minimum": 1, "maximum": 20, "default": 5},
                  "include_history": {"type": "boolean", "default": False}}
for _name in ("robot_remember_location", "robot_remember_object"):
    TOOL_SCHEMAS[_name]["parameters"]["properties"]["image_path"] = _MEMORY_IMAGE
    TOOL_SCHEMAS[_name]["description"] += " If MSI configured, queue meaningful report, optional existing color image; no periodic capture."
TOOL_SCHEMAS["robot_find_object"]["parameters"]["properties"]["semantic_search"] = {"type": "boolean", "default": False}
TOOL_SCHEMAS["robot_find_object"]["description"] += " Optional MSI semantic candidates; search if no exact local record and configured. Not verified current locations."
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
TOOL_SCHEMAS["robot_get_safe_distance"] = {"name":"robot_get_safe_distance","description":"Read fresh forward depth; unknown geometry, missing coverage or stale frames = unsafe. Never authorizes reverse/turns.","parameters":{"type":"object","properties":{},"required":[]}}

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
