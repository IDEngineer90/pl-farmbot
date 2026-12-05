# schemas.py - one JSON-schema dict per tool. Kept specific about the
# maintenance-mode side effects and the never-recompile-on-upload design,
# since those are exactly the details that prevent a tool being mis-used
# (e.g. calling firmware_upload expecting it to also resume movement, or
# expecting it to recompile from whatever's currently in source control).

_TARGET_ENUM = {"type": "string", "enum": ["teensy41", "mega"]}

TOOL_SCHEMAS = {

    "firmware_list_targets": {
        "name": "firmware_list_targets",
        "description": (
            "List the known firmware targets (teensy41 = AR4 arm, mega = "
            "platform/digger base Arduino): board FQBN, which maintenance "
            "handshake owns its USB port, the currently-recorded active "
            "build_id, and every build_id ever built for it. Read-only."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "firmware_get_version": {
        "name": "firmware_get_version",
        "description": (
            "Report the locally-recorded active/last-verified build_id for "
            "a target. Does NOT re-probe the device - call firmware_verify "
            "for that. Neither sketch currently reports a build-id/version "
            "string over serial, so this cannot detect firmware flashed "
            "outside this pipeline (e.g. manually via the Arduino IDE)."
        ),
        "parameters": {
            "type": "object",
            "properties": {"target": _TARGET_ENUM},
            "required": ["target"]
        }
    },

    "firmware_build": {
        "name": "firmware_build",
        "description": (
            "Save `source` as a brand-new, permanently-versioned .ino file "
            "for `target` (never overwrites a prior version) and compile it "
            "with arduino-cli. Returns a build_id plus compile_ok - does "
            "NOT touch the robot at all, no maintenance mode involved. "
            "Pass the full .ino text, not a path - this tool creates the "
            "file itself. If compile_ok is false, call "
            "firmware_get_build_log with the returned build_id to see why "
            "before trying again."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "target": _TARGET_ENUM,
                "source": {"type": "string", "description": "Full .ino source text."},
                "revision": {"type": "string", "description": "Optional free-form tag (e.g. a git commit hash) for your own tracking."},
                "based_on": {"type": "string", "description": "Optional build_id this revision was derived from, for your own tracking."},
            },
            "required": ["target", "source"]
        }
    },

    "firmware_get_build_log": {
        "name": "firmware_get_build_log",
        "description": "Read the full arduino-cli compiler output for a given build_id, to diagnose a compile_ok:false result.",
        "parameters": {
            "type": "object",
            "properties": {"target": _TARGET_ENUM, "build_id": {"type": "string"}},
            "required": ["target", "build_id"]
        }
    },

    "firmware_upload": {
        "name": "firmware_upload",
        "description": (
            "Flash an ALREADY-COMPILED build_id (from firmware_build) onto "
            "the real device - never recompiles. First enters maintenance "
            "mode (stops the target, releases its USB port - "
            "arm_enter_maintenance for teensy41, platform_enter_maintenance "
            "for mega), refusing every movement tool for that subsystem "
            "until maintenance mode is exited. On success, maintenance mode "
            "stays ENGAGED - you must call firmware_verify next, which is "
            "what actually resumes movement. On failure, maintenance mode "
            "also stays engaged (the device state is unknown); consider "
            "firmware_restore rather than retrying blind. For "
            "target=teensy41 specifically: if the board doesn't auto-enter "
            "its bootloader (first flash, or a crashed sketch that can't "
            "catch the reboot signal), this returns "
            "status=\"needs_physical_action\" with an action_required "
            "string instead of failing or hanging - relay that instruction "
            "to a human (it names the physical button to press) and call "
            "firmware_upload again with the same build_id; the port stays "
            "released so the retry is safe."
        ),
        "parameters": {
            "type": "object",
            "properties": {"target": _TARGET_ENUM, "build_id": {"type": "string"}},
            "required": ["target", "build_id"]
        }
    },

    "firmware_verify": {
        "name": "firmware_verify",
        "description": (
            "Probe the just-flashed device for a liveness response (NOT a "
            "true build-id confirmation - see firmware_get_version's "
            "description for why). On success, records build_id as the new "
            "active/last-verified build and exits maintenance mode (movement "
            "resumes). On failure, leaves maintenance mode engaged - call "
            "firmware_restore instead of assuming the device still works."
        ),
        "parameters": {
            "type": "object",
            "properties": {"target": _TARGET_ENUM, "build_id": {"type": "string"}},
            "required": ["target", "build_id"]
        }
    },

    "firmware_restore": {
        "name": "firmware_restore",
        "description": (
            "Re-run the upload+verify sequence for a prior build_id - the "
            "rollback path after a bad firmware_upload/firmware_verify. "
            "Defaults to the last build_id that actually passed "
            "firmware_verify if build_id is omitted."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "target": _TARGET_ENUM,
                "build_id": {"type": "string", "description": "Omit to restore the last verified-good build."},
            },
            "required": ["target"]
        }
    },

}
