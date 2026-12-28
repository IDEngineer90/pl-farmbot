# Role-scoped Hermes robot toolsets

This branch builds on **compact-tool-schemas**. That branch reduces
description text; this branch also filters which tools an agent receives.
It does not change controller code, function arguments, schemas, handler
implementations, motion limits, lease logic, approval requirements, or models.

## Recommended first deployment

The existing `default` profile is assumed to be the routine Operator in this
example. If the Operator has a separate profile, use its actual name instead.
On the Pi, from the project checkout:

```bash
git status --short
git fetch origin
git switch agent-role-toolsets
python3 -m unittest test_agent_tool_roles test_schema_audit -v
python3 install_agent_tools.py --profile default --role operator
```

The last command is a dry run. It lists exactly which custom robot tools
will be registered. It does not change any profile or start hardware.

Before applying, physically stop the robot, ensure no motion/task is active,
and stop the target Hermes gateway and any other CLI sessions for that profile.
Do not do this during firmware maintenance or motion.

```bash
hermes -p default gateway stop
python3 install_agent_tools.py --profile default --role operator --apply
hermes -p default plugins enable rover_control
hermes -p default plugins enable robot_power
hermes -p default prompt-size
```

Only enable the selected plugins if they are not already enabled. Restart
the gateway if it was previously running; open a fresh chat/session so the
new schemas are used. Verify actual tool names and count on the target Hermes
installation before authorizing motion. Use simulated/read-only checks first.
Keep the existing `ROVER_PROJECT_DIR` and model endpoint settings.

On the normal Hermes installation the default profile is `~/.hermes`;
named profiles are `~/.hermes/profiles/NAME`. For a custom Hermes root pass
`--hermes-root /actual/hermes/root`. The installer refuses a symlinked
plugins directory. A default plugin directory may also be inherited by
other profiles in some Hermes versions: configure those profiles explicitly
before starting them, and verify their prompt sizes individually.

## Agent roles

Choose a role when creating or preparing a profile/session. Run
`python3 install_agent_tools.py --help` for all role options. For example:

```bash
python3 install_agent_tools.py --profile thinker --role thinker
python3 install_agent_tools.py --profile developer --role developer
python3 install_agent_tools.py --profile navigation --role navigation
```

These commands only preview. Named profiles must already exist before
applying. Repeat with `--apply` after stopping the affected process, and
enable the listed plugins as needed. Do not start hardware-capable profiles
concurrently. The role names are tool bundles, not requirements for permanent
agents. A future supervisor can prepare temporary agents using these roles.

| Role | Robot tools | Responsibility |
|---|---:|---|
| operator | 20 | Status, safe manual motion, leases, stop, mission monitoring, skills, power |
| navigation | 15 | Localization, route plans, gated navigation and cancellation |
| manipulation | 20 | AR4 state, initialization, supervised pick/place, stop |
| vision | 8 | RGB-D capture, depth, object detection and scan evidence |
| thinker | 12 | Advisory diagnostics, planning, failure analysis |
| developer | 14 | Proposal-only code/skill development, recorded test evidence |
| supervisor | 11 | Optional advisory Hermes client for the Python supervisor |
| mapping | 15 | First survey, mapping and localization lifecycle |
| exploration | 15 | Bounded, supervised survey workflow |
| arm_scanning | 14 | Taught arm scan patterns and approval-gated execution |
| memory | 10 | Shared advisory memory |
| training | 13 | Passive recording and dataset evidence |
| mission | 14 | Mission lifecycle and reporting |
| maintenance | 16 | Firmware maintenance, only under direct human supervision |

Additional narrow roles cover arm commissioning, arm planning, calibrated
motion, map administration, auxiliary motor and energy, survey reporting,
development review, learning, and mapped memory. The complete allowlists
are in `agent_tool_roles.py`; every tool declared by the six original
plugins appears in at least one role. No role exceeds 20 robot plugin tools.
The `non_digger_homing` role is **not** for the current digger configuration
unless an operator independently establishes that the non-digger precondition
holds. Never substitute this role for ordered homing.

The `memory_mapped` standalone role requires explicit
`ROBOT_MEMORY_MAP_READS=1`, `ROVER_PROJECT_DIR`, and `ROVER_RUNTIME_DIR`
in the existing memory plugin configuration. Otherwise its original
conditional registration will fail the filtered role check; do not invent
map evidence or bypass the prerequisite.

## Operator prompt budget

The Operator exposes 18 rover tools + two power tools. From the compact
branch's schema modules, their combined compact JSON is **7,246 bytes**
(6,374 + 872), excluding OpenAI/Hermes envelope overhead. This measurement
does not include unrelated built-in Hermes tools, the system prompt, skills,
memory, or history. The unfiltered rover schema module alone has 143
entries and 63,285 bytes; the runtime rover also registers additional
memory/scan/training tools, for 182 declared tools. Do not treat JSON byte
count as token count or claim a measured inference speedup.

On the Pi:

```bash
hermes -p default prompt-size
```

The rover/power entries should contain 18 and two tools when enabled.
The total may exceed 20 because Hermes's built-in or unrelated plugins
are separate. Use the profile's Hermes tools configuration to tune these
after checking that necessary capabilities remain. Role scoping is not a
reason to remove local stops, watchdogs or other deterministic safety
functions. Set the model context length only after seeing the complete
new prompt. A 16K starting point may be suitable if the complete prompt
and expected history fit; otherwise increase it.

## What the installer changes

The repository's normal plugins remain untouched. The installer generates
role-specific copies of the six robot plugin packages in the selected
profile. For selected plugins it filters the manifest and wraps tool
registration. The original registration is executed with a collecting
context; only allowed registrations are published, after all expected names
are present. Original handler and schema objects pass through unchanged.
Inactive robot plugins receive zero-tool shadow packages. Unrelated plugins,
SOUL, memory, model, configuration and session files are not edited.

The installer backs up the previous six package directories under the
profile home and prints the exact backup directory. Install staging is
validated before replacing any package. A failed replacement restores the
old managed packages. If a successful install needs to be undone, stop the
profile again, move the six generated directories out of its plugins
directory, and move only the backed-up original directories back from the
printed backup. Do not touch unrelated plugin directories or delete the
backup until you have verified the profile. A backup can contain symlinks;
preserve them when moving it.

The role filter controls **LLM-visible schemas**, not OS permissions, role
authorization, or exclusive hardware ownership. It is not a sandbox. The
existing motion guards, human confirmations, controller interlocks and
leases remain authoritative. Do not create concurrent direct AR4 clients:
the current serial ownership and task state are process-local. Process
lifecycle, safe handoff, role-specific SOULs, permission policy, and automatic
dynamic role switching are separate supervisor integration work. No automatic
motion, approval, firmware updates, or restart is added here.

## Tests

```bash
python3 -m unittest test_agent_tool_roles test_schema_audit -v
```

Tests validate full declared-name coverage, maximum role count, Operator
schema bytes, manifest generation, exact schema/handler pass-through,
missing-tool failure before registration, installer backups, and injected
rollback behavior. The new registration test uses fixture plugins, not a
live Hermes gateway. Hardware or actual model inference needs Pi-side
validation.
