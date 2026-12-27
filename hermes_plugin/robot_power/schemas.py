# schemas.py - one JSON-schema dict per tool. All six are pure readers of
# files battery_monitor.py/PL3.7.py write - none of them touch Bluetooth
# or hardware directly, and none of them are needed for the actual
# measurement/logging to happen (that runs continuously regardless of
# whether anything ever calls these).

TOOL_SCHEMAS = {

    "robot_get_battery_status": {
        "name": "robot_get_battery_status",
        "description": (
            "Read last voltage/current/power/SOC%/temperatures/charge_state and age. stale=true is "
            "last-known, never live."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "robot_get_energy_usage": {
        "name": "robot_get_energy_usage",
        "description": (
            "Wh consumed: today resets local midnight; mission resets on mission_start; per_seedling "
            "returns average/recent events (completed task id/name must contain 'seedling')."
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
            "Estimate minutes to fixed SOC reserve (not distance) from instantaneous discharge; noisy with "
            "varying load. null+reason if idle/charging/stale. reserve_reached=true: relay notice_to_user "
            "and return to charge rather than continue mission."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "robot_get_power_status": {
        "name": "robot_get_power_status",
        "description": (
            "Combined battery status, today/mission Wh and runtime estimate for continue-vs-recharge "
            "decision. Use individual battery/energy/runtime tools for specific questions."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "robot_get_motion_health": {
        "name": "robot_get_motion_health",
        "description": (
            "Read earlier/recent Wh/seedling trend, increased consumption flag, median power by drive/auger "
            "pulse type/direction and 24h inferred resistance faults. energy_per_metre_wh unavailable "
            "pending live GPS/distance data."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []}
    },

    "robot_get_fault_history": {
        "name": "robot_get_fault_history",
        "description": (
            "Newest battery electrical/BLE, platform Arduino serial, arm Teensy serial and possible "
            "mechanical resistance faults. Resistance is inferred from excess drive/auger pulse power, not "
            "confirmed wear."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "since_hours": {"type": "number", "description": "Lookback hours; omit for all time."},
                "category": {"type": "string", "enum": ["battery_electrical", "battery_comms", "platform_comms", "arm_comms", "possible_mechanical_resistance"]},
                "limit": {"type": "integer", "default": 50, "minimum": 1, "maximum": 500}
            },
            "required": []
        }
    },

}
