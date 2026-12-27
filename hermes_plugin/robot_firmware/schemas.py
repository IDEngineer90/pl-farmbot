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
            "Read configured targets (teensy41=AR4, mega=platform/digger), board FQBN, maintenance "
            "handshake, recorded active and historical build IDs."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "firmware_get_version": {
        "name": "firmware_get_version",
        "description": (
            "Read recorded active/last-verified build_id; no device probe (use firmware_verify). Sketches "
            "report no serial build ID, so external flashes cannot be detected."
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
            "Save full .ino source text (not path) as new immutable target revision; compile with "
            "arduino-cli. Returns build_id/compile_ok; no hardware or maintenance. On compile failure "
            "inspect firmware_get_build_log before retry."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "target": _TARGET_ENUM,
                "source": {"type": "string", "description": "Full .ino source text."},
                "revision": {"type": "string", "description": "Optional revision tag (e.g. commit hash)."},
                "based_on": {"type": "string", "description": "Optional parent build_id."},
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
            "Flash existing compiled build_id; no recompile. Enter target maintenance (stop, release USB, "
            "refuse motion). On success or failure maintenance stays engaged; verify next on success, "
            "consider restore on failure, never retry blind. Teensy needs_physical_action: relay "
            "action_required to human, then retry same build_id with USB still released."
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
            "Probe device liveness, not build identity. Success records active/verified build_id and exits "
            "maintenance (movement resumes); failure retains maintenance, use firmware_restore."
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
            "Rollback via upload+verify of prior build_id; omit ID for last verified-good build."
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
