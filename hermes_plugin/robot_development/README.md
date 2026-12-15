# robot_development (experimental, disabled unless explicitly enabled)

A proposal-only Hermes plugin for the robot's useful-work and improvement cycle.
All records are unverified agent reports. This plugin never runs generated code,
calls hardware, changes configurations, installs software, sends messages,
makes purchases, or approves its own requests. Do not give the development
agent unrestricted terminal, firmware, wallet, or production write access.
A separate operator-controlled test environment is required for candidate code.

## Workflow
1. Inspect self and use existing read-only rover/power/vision tools for evidence.
2. Record task opportunities, failures, capability gaps and research.
3. Store proposed tools or skills as inert text, with a test/safety plan.
4. An operator reviews and runs tests in a separate environment without robot
   hardware, secrets or production access. Record evidence afterward.
5. Record a pending review request. No approval or deployment action exists
   in this plugin. Human review, independent validation and a separate
   deployment process are required.

Economic records are estimates, not real accounting or spendable funds.
Only an authorized owner may accept work, contact customers or spend money.

## Installation (after review, in a test Hermes profile)
Follow the same plugin installation procedure as robot_power, copying this
directory into the test profile's plugins directory and enabling
robot_development in that profile only. Set ROVER_PROJECT_DIR to the project
directory for read-only battery telemetry. Do not enable on the live robot
until integration tests and review are complete. No new Python dependencies.

The SQLite database is under ~/.local/state/pl-farmbot-development and is not
part of the git checkout. It contains unverified records and candidate source;
do not store secrets or personal/customer data. Restrict access to the test
account. This is not a security sandbox for an agent with other powerful tools.

## Known limitations
Discovery, research, code generation, external tests and model benchmarks are
agent/operator activities; these tools record their results rather than
performing them. No automatic scheduling or live perception integration yet.
The record list returns metadata only; inspect the database offline for details.
Budget values are approximate floating-point planning figures, not audited
accounting. No real payment integration. No automatic merge or deployment.
