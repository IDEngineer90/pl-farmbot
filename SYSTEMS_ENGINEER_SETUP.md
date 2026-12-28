# Systems Engineer — Hermes on Raspberry Pi

## Purpose and tool budget

A compact evidence collector for Gemma, not a robot operator. Current priority: establish the robot's actual state, then prove accurate arm/TCP/camera calibration and vision-guided grasping; verify map commissioning and localization prerequisites. Operations authorizes physical experiments; Development implements changes; QA verifies results.

The role exposes 8 custom tool schemas: existing `robot_self_check`, `robot_where_am_i`, `robot_diagnose`, `robot_get_power_status`, `robot_get_fault_history`; new `pi_probe`, `agent_discover`, `agent_call`. It does not load rover_control or motion tools. The optional vision_evidence role exposes just platform_capture_image, platform_get_depth, platform_describe_image through the existing controller camera bridge. No new camera implementation. Actual tool count also depends on enabled Hermes built-ins/MCP.

The `pi_probe` tool executes fixed read-only command groups (host, versions, devices, ports, services, repo) with timeouts, no shell, and bounded output. Its mapping group only reads selected snapshot fields, not an entire map. Missing packages, services, or snapshots are diagnostic evidence, not a reason to change the live system. The supervisor's existing tools require its running socket; power tools require recorded battery data.

## Install separately from the active robot checkout

Run on the Pi as the existing non-root Hermes user. Stop physical work and ensure the robot is parked before commissioning new profiles. No switch of the active controller branch is needed. The example uses ~/Desktop/PL as the actual controller folder; adjust if different. Use a fresh worktree path.

```bash
cd ~/Desktop/PL
git fetch origin
git worktree add --detach ~/Desktop/PL-systems-engineer origin/systems-engineer
cd ~/Desktop/PL-systems-engineer
python3 -m unittest test_agent_tool_roles test_schema_audit test_pi_diagnostics -v
hermes profile list
hermes profile create systems-engineer
hermes -p systems-engineer setup
```

If the profile exists, do not recreate it; stop its gateway and CLI sessions before changing it. During setup select the existing local model endpoint (for example the Pi's Ollama tunnel at http://127.0.0.1:11435/v1, if that is the actual working base URL) and a model that already passes tool-calling tests. Start with a small proven model for probes; increase only if measured diagnostic quality requires it. Do not copy the operator's full memory, skills, channels or credentials wholesale.

```bash
cd ~/Desktop/PL-systems-engineer
P="$HOME/.hermes/profiles/systems-engineer"
[ ! -f "$P/SOUL.md" ] || cp -p "$P/SOUL.md" "$P/SOUL.md.backup.$(date +%s)"
install -m 600 agent_profiles/systems-engineer/SOUL.md "$P/SOUL.md"
# Preserve unrelated .env settings, replace only the project-directory entry.
(umask 077; touch "$P/.env")
sed -i '/^ROVER_PROJECT_DIR=/d' "$P/.env"
printf 'ROVER_PROJECT_DIR=%s\n' "$HOME/Desktop/PL" >> "$P/.env"

python3 install_agent_tools.py --profile systems-engineer --role systems_engineer
python3 install_agent_tools.py --profile systems-engineer --role systems_engineer --apply
hermes -p systems-engineer plugins enable pi_supervisor
hermes -p systems-engineer plugins enable robot_power
hermes -p systems-engineer plugins enable pi_diagnostics
hermes -p systems-engineer tools
hermes -p systems-engineer prompt-size
```

If your controller uses a nondefault ROVER_RUNTIME_DIR, mirror that exact setting into this profile's .env. In the tools UI for both CLI and the gateway/API platform, disable unrelated built-ins, especially raw terminal, file editing, code execution, delegation, scheduling, and other plugins. Enable only the three diagnostic plugin toolsets; confirm actual available names, not just a count. Older Hermes versions may differ in their tool UI, so check the installed help and inspect the actual tool inventory before starting the gateway. Role-scoping is a schema filter, not an OS security boundary. For unattended use, enforce filesystem/OS permissions and limit which service APIs this profile can reach; do not rely on SOUL instructions alone.

First local test (fresh session):
```bash
hermes -p systems-engineer chat --toolsets pi_supervisor,robot_power,pi_diagnostics -q "Call pi_probe with group versions. Report actual values and any errors. Do not initiate movement."
```

Then ask for one group at a time: devices, ports, services, repo, mapping; call robot_self_check; report arm calibration as unknown if not verified. No new physical work is authorized by these checks. Start the existing Hermes gateway/Paperclip integration only after tool inventory is confirmed, using a unique local agent endpoint and the same forwarding/authentication pattern as the other Pi profiles. Paperclip task creation, updating and automatic report sync depend on your existing bridge; this change does not implement that bridge.

## Optional: read-only Vision evidence gateway

Use the new restricted vision-evidence profile, not an unrestricted Operator or mapping profile. The camera bridge must already work. Keep the robot stationary during the initial tests; the controller must own the camera pipeline.

```bash
cd ~/Desktop/PL-systems-engineer
hermes profile create vision-evidence
hermes -p vision-evidence setup
V="$HOME/.hermes/profiles/vision-evidence"
[ ! -f "$V/SOUL.md" ] || cp -p "$V/SOUL.md" "$V/SOUL.md.backup.$(date +%s)"
install -m 600 agent_profiles/vision-evidence/SOUL.md "$V/SOUL.md"
(umask 077; touch "$V/.env")
sed -i '/^ROVER_PROJECT_DIR=/d' "$V/.env"
printf 'ROVER_PROJECT_DIR=%s\n' "$HOME/Desktop/PL" >> "$V/.env"
python3 install_agent_tools.py --profile vision-evidence --role vision_evidence
python3 install_agent_tools.py --profile vision-evidence --role vision_evidence --apply
hermes -p vision-evidence plugins enable rover_control
hermes -p vision-evidence tools
hermes -p vision-evidence prompt-size
```

Only enable the 3 rover_control evidence tools in CLI and API/gateway. Other profiles with direct serial access must not be started merely to serve evidence. Set the Vision model/provider as appropriate; configured platform_describe_image uses the existing vision integration.

Pick an unused localhost port (example 8649; see `ss -lnt`). Configure the API server only in the new Vision profile, and place its key in the private peer configuration file. The example assumes this is the only configured peer and refuses to overwrite a peer configuration. Do not print/save a key to Git. If you already have a peer file or an API server on the Vision profile, merge manually.

```bash
python3 - <<'PY'
from pathlib import Path
import json, os, secrets
home = Path.home()
env = home / ".hermes/profiles/vision-evidence/.env"
peers = home / ".config/pl-farmbot/systems-engineer-peers.json"
if peers.exists():
    raise SystemExit("Peer file exists. Merge manually; not overwritten.")
old = env.read_text()
if any(line.startswith("API_SERVER_") for line in old.splitlines()):
    raise SystemExit("API_SERVER configuration exists. Review it manually.")
key = secrets.token_urlsafe(32)
os.umask(0o077)
peers.parent.mkdir(parents=True, exist_ok=True)
with peers.open("x") as f:
    json.dump({"vision-evidence": {"port": 8649, "model": "vision-evidence", "key": key}}, f)
with env.open("a") as f:
    f.write("\nAPI_SERVER_ENABLED=true\nAPI_SERVER_HOST=127.0.0.1\nAPI_SERVER_PORT=8649\n"
            "API_SERVER_MODEL_NAME=vision-evidence\nAPI_SERVER_KEY=" + key + "\n")
env.chmod(0o600)
peers.chmod(0o600)
PY
hermes -p vision-evidence gateway start
```

Verify the listening port and that only the three Vision tools are exposed by the gateway. Request a stationary camera capture from Systems Engineer:
```bash
hermes -p systems-engineer chat --toolsets pi_supervisor,robot_power,pi_diagnostics -q "Call agent_discover, then ask vision-evidence for a stationary RGB-D observation and a measured distance, if available. Return capture ID and units. Do not move anything."
```

Agent calls are synchronous localhost HTTP with bounded responses and a 60-second socket timeout; a timeout is an unknown remote outcome, not cancellation. Do not retry automatically. If a shared GPU cannot serve both agents promptly, use sequential Paperclip tasks instead. Additional mapping/memory peer names are supported in the configuration but no gateway or restricted role for those peers is provisioned here; don't connect them until an evidence-only toolset is verified.

## Acceptance and rollback
Offline tests verify roles, schemas, backup/rollback, probes, peer routing, and failure handling; actual Pi/Hermes/gateway, camera and controller behavior require commissioning. Confirm a read-only probe returning real evidence and no motion before assigning real tasks.
The branch leaves main and the live checkout unchanged. The installer prints backups of the old target-profile plugins; restore only those directories after stopping the affected profile, as described in AGENT_TOOL_ROLES.md. Restore the backed-up SOUL if needed. Never change or stop the active robot controller for this installation alone.
