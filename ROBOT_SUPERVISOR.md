# Pi wake-up supervisor

The supervisor starts a session at boot, checks local observations every 30 seconds while awake, restores context and selects a suggested review task. Hermes on the Pi can query it on demand. It runs without a model or a laptop. A Samsung supervisor can delegate these tools to its Pi agent. No public HTTP endpoint or push notification is installed.

**This is advisory software.** It never drives, homes the arm, touches serial devices, records a map, changes commissioning data, grants permission or resumes motion. It only requests `get_status` and `check_clearance` from PL on localhost. Its HOLD and SLEEPING states control the supervisor alone. They cannot stop another controller.

## Install on the Pi

Use the existing Pi project environment with Python 3.11+ and NumPy. Run from the checkout containing these files, as the account that owns PL and the Pi Hermes profile. Set the same absolute paths in all three processes. A different runtime directory hides mission and control markers. Use a short path for the Unix socket.

```bash
cd "$HOME/Desktop/PL"
export ROVER_PROJECT_DIR="$PWD"
export ROVER_RUNTIME_DIR="$PWD/.robot_runtime"
export PYTHON="$PWD/.venv/bin/python3"
"$PYTHON" -m unittest -v test_robot_supervisor
bash install_supervisor.sh
systemctl --user status robot-supervisor.service --no-pager
"$PYTHON" robot_supervisor.py robot_wakeup
```

Adjust PYTHON to the existing PL environment. The installer copies the user service and writes a paths override, enables it and restarts only this supervisor. To run before login, enable lingering for this account if it isn't already enabled. This affects all its enabled user services. Check them first.

```bash
systemctl --user list-unit-files --state=enabled
loginctl show-user "$USER" -p Linger
sudo loginctl enable-linger "$USER"
```

Install the Hermes client in the Pi profile. Use the profile's plugins directory if different. Keep the same environment variables in the process that launches Hermes and restart that process when idle after enabling the plugin.

```bash
mkdir -p "$HOME/.hermes/plugins/pi_supervisor"
cp hermes_plugin/pi_supervisor/{__init__.py,plugin.yaml} "$HOME/.hermes/plugins/pi_supervisor/"
hermes plugins enable pi_supervisor
hermes plugins doctor pi_supervisor
```

A private Unix socket under `$ROVER_RUNTIME_DIR/supervisor` connects the plugin to one daemon per runtime directory. CLI and Hermes requests refresh the report. Use `journalctl --user -u robot-supervisor.service -n 50` for changes to status. To roll back, disable the plugin and stop the service with `systemctl --user disable --now robot-supervisor.service`. This leaves session records in place.

## First boot and daily use

A HOLD at startup is expected if PL, the mission file, fresh localization, camera coverage, watchdog replies or adequate charge are missing. A missing stop acknowledgement also causes HOLD. Check the individual findings before taking action. **READY_FOR_REVIEW only means that the listed observations passed.** The separate [navigation checks](CONTINUOUS_EXPLORATION.md) still apply. PL and [native localization](mapping/NATIVE.md) must be started separately. Firmware calibration lives in the controlling Hermes process. Use `arm_get_status` there and verify the actual arm and carriage position locally. No status here proves physical stillness.

| Hermes tool | Result |
| --- | --- |
| robot_wakeup | Refresh the existing session or leave sleep and open a new session. Read health, context and today's plan. |
| robot_self_check | Read host resources, PL, Mega watchdog observations, depth, battery, positioning and the experience source. |
| robot_where_am_i | Read coordinates in the configured RTAB-Map or GNSS/VO frame. Invalid fixes omit coordinates. |
| robot_restore_context | Retrieve the last supervisor checkpoint, current mission, recent run states, open tasks, proposals and recovery results. |
| robot_daily_plan | List checks first, then pending mission review, scheduled objectives and reported failures. |
| robot_select_next_task | Return one suggestion or null. Selection never claims or completes work. |
| robot_diagnose | Match each finding with a suggested investigation. |
| robot_recover_service | Preview one failed auxiliary service. See below for execution. |
| robot_review_experience | Summarize up to 250 latest reported successes, failures and lessons in the local development database. |
| robot_self_improve | Save a proposed offline test based on failure records or current faults. Repeated identical evidence reuses the proposal. |
| robot_sleep | Check for pending work and an idle base, checkpoint and pause periodic planning until wake or the next Pi boot. |

All tools except recovery take an empty object. CLI equivalents use the same tool names, for example `python3 robot_supervisor.py robot_diagnose`. The Pi's local date selects optional objectives from `supervisor_schedule.json` in the project folder. Titles are data. Do not use them as commands. Omit the date for a daily objective. Smaller priority numbers come first, from 1 to 9. Edit or remove completed objectives locally.

```json
{
  "tasks": [
    {"title": "Review greenhouse inspection results", "priority": 2},
    {"title": "Check the warehouse survey report", "date": "2027-01-10", "priority": 4}
  ]
}
```

State changes are checkpointed atomically in `supervisor/state.json` inside the runtime directory. The checkpoint keeps the previous session, current session, up to 50 proposals and the last attempted recovery per service. A checkpoint is historical evidence. Queries use fresh inputs. The active task marker, the five newest Phase 4 run files, mission state and up to 32 open [development tasks](hermes_plugin/robot_development/README.md) supply context. The development database is opened read-only in the same account. Absent history is reported explicitly. Agent records are unverified. There is no training, code deployment or automatic task replay.

## Optional support service recovery

Recovery works only for separately installed and reviewed user units named `robot-telemetry.service` (telemetry) or `robot-memory-sync.service` (memory_sync). This installer does not create either unit. Verify their contents and dependencies have no actuator or controller access. Without a failed allowlisted unit, recovery refuses. No agent-supplied unit names, shell commands, sudo, start-on-boot recovery attempts or controller restarts are supported.

1. On the Pi, inspect the failed unit and its logs. Confirm that the base, arm, carriage and auxiliary motor are stationary and physically isolate motion power. Keep power isolated throughout the attempt.
2. Request a preview with `robot_recover_service({"service":"telemetry"})`. The supervisor requires a failed unit, complete idle checks, a readable development database, no control lease and the shared action lock.
3. At the operator terminal run `python3 robot_supervisor.py approve-recovery --service telemetry` and follow the prompt. This creates a single-use 45-second permit bound to the service, supervisor session and controller motion epoch.
4. Request `robot_recover_service({"service":"telemetry","execute":true})` or use `python3 robot_supervisor.py robot_recover_service --service telemetry --execute`. Preconditions are checked again. The supervisor records the attempt before restarting and polls the unit state afterward. A five-minute cooldown applies even to unknown outcomes. Check logs before considering any further action.

Local file permissions coordinate cooperating processes. They cannot protect against another program with the same user's shell or file access. Keep operator credentials and terminal access separate from agents. The supervisor never decides to release physical isolation.

## Validation

Run the tests in an isolated checkout. They simulate the controller and service manager, use temporary files and SQLite, and exercise the client and server over connected sockets. The full listener test also starts a separate daemon with hardware reads stubbed. It skips if the host blocks creating Unix sockets. On the Pi, verify that test runs, check boot before login and compare reports with known landmarks, real battery readings and the PL interface. Confirm HOLD with unavailable input, sleep persistence across a service restart and a new advisory session after reboot. Keep motion disabled during these checks.
