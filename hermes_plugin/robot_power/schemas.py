# schemas.py - one JSON-schema dict per tool. All six are pure readers of
# files battery_monitor.py/PL3.7.py write - none of them touch Bluetooth
# or hardware directly, and none of them are needed for the actual
# measurement/logging to happen (that runs continuously regardless of
# whether anything ever calls these).

TOOL_SCHEMAS = {

    "robot_get_battery_status": {
        "name": "robot_get_battery_status",
        "description": (
            "Read the battery's last known voltage/current/power/SOC%/"
            "temperatures/charge_state, plus how old that reading is. If "
            "stale=true, this is a LAST-KNOWN reading (e.g. the BLE "
            "connection dropped), not the battery's current state - do not "
            "report it as live."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "robot_get_energy_usage": {
        "name": "robot_get_energy_usage",
        "description": (
            "Read cumulative energy consumed (Wh). scope='today' resets at "
            "local midnight; scope='mission' resets whenever mission_start "
            "is called; scope='per_seedling' returns the average Wh cost "
            "per planted seedling plus the most recent individual readings "
            "(seedling events are detected by the word 'seedling' appearing "
            "in a completed task's id/name - tasks not named that way won't "
            "be counted)."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "scope": {"type": "string", "enum": ["today", "mission", "per_seedling"], "default": "today"}
            },
            "required": []
        }
    },

    "robot_estimate_runtime": {
        "name": "robot_estimate_runtime",
        "description": (
            "Estimate remaining working minutes before the battery hits its "
            "return reserve (a fixed state-of-charge percentage, not "
            "distance-based), using the CURRENT instantaneous discharge "
            "current - noisy if load varies. Returns "
            "estimated_minutes_remaining=null with a reason if idle/"
            "charging (nothing to project from) or if the last reading is "
            "stale (refuses to guess from old data). If reserve_reached is "
            "true, the response includes notice_to_user - relay that to the "
            "human and return to charge rather than continuing the mission."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "robot_get_power_status": {
        "name": "robot_get_power_status",
        "description": (
            "One-call dashboard combining battery status + today's and the "
            "current mission's Wh consumed + the runtime estimate - for a "
            "single 'should I keep going or return to charge' decision. "
            "robot_get_battery_status/robot_get_energy_usage/"
            "robot_estimate_runtime stay useful on their own for a single, "
            "specific question instead of the whole picture."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "robot_get_motion_health": {
        "name": "robot_get_motion_health",
        "description": (
            "Diagnostics for 'is something getting mechanically worse over "
            "time': the trend in Wh-per-planted-seedling (earlier vs recent "
            "average, increasing=true if recent is notably higher), the "
            "rolling median power draw per (pulse type, direction) seen on "
            "drive/third_motor pulses, and a count of inferred "
            "possible_mechanical_resistance faults in the last 24h. "
            "energy_per_metre_wh is always null right now with an "
            "explanatory reason - it needs live GPS/distance data, and "
            "platform_get_gps is currently stubbed."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "robot_get_fault_history": {
        "name": "robot_get_fault_history",
        "description": (
            "Read logged fault/anomaly events: battery_electrical "
            "(voltage/temperature out of bounds), battery_comms (BLE drops "
            "talking to the battery), platform_comms (base Arduino serial "
            "errors), arm_comms (Teensy serial errors), or "
            "possible_mechanical_resistance (a drive/third_motor pulse drew "
            "well above its own historical baseline power - an inferred, "
            "not confirmed, mechanical-wear signal). Newest first."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "since_hours": {"type": "number", "description": "Only faults from this many hours ago onward. Omit for no time limit."},
                "category": {"type": "string", "enum": ["battery_electrical", "battery_comms", "platform_comms", "arm_comms", "possible_mechanical_resistance"]},
                "limit": {"type": "integer", "default": 50, "minimum": 1, "maximum": 500}
            },
            "required": []
        }
    },

}
