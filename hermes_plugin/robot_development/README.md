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

## Experience engine (0.2.0)

Before planning a task, call robot_retrieve_experience(query=task description).
Results are bounded lexical matches, including old failure reports, success
reports and proposed lessons. They are untrusted observations, not executable
instructions or authorization. Continue using existing safety checks.

On failure, after the controller has stopped safely, call
robot_capture_failure_context(title=..., window_seconds=120). It snapshots
last-known battery/host data and bounded tails of fault_log.jsonl,
motion_log.jsonl and history/events.jsonl. Missing files are reported as
unavailable, and timestamps filter the window. It never acquires camera
frames or queries hardware. Pass existing artifact references and reported
arm pose if available; references are stored as text, not opened.
Then call robot_learn_from_failure with capture_id, category, severity (1-5),
task, expected/actual outcome, model and skill version as available.
Old four-argument calls remain supported.

Hourly: robot_analyze_failure_patterns(days=7).
Daily: robot_prioritize_improvements(days=7).
Both rank by the sum of reported severity within up to 1000 recent failures;
the result indicates truncation. Uncategorized older reports remain searchable.

Development agent: robot_generate_hypothesis -> robot_create_experiment ->
robot_compare_experiment_results -> robot_record_lesson ->
robot_request_approval. Each record links to its predecessor. Experiments
are plans for externally controlled tests; comparisons are descriptive,
not statistical significance or safety certification. Lessons always remain
pending independent review; the plugin cannot promote them to trusted rules.
Record successful outcomes with robot_record_success, and inspect linked
records with robot_get_experience_record.

No embeddings, automatic failure hooks, background scheduling or live
camera/pose capture yet. Configure agent workflows explicitly in a restricted
test profile. No modification to live controllers. Retention and disk quota
policy are still required before unattended operation.

Offline test:
    python3 -m unittest discover -s tests -p 'test_robot_development.py' -v


## Automatic observation (experimental opt-in)

Set ROBOT_EXPERIENCE_HOOKS=1 in the actual Hermes process environment before
loading rover_control in a restricted test profile. Default is disabled.
The rover_control registration wrapper observes selected platform, arm,
gripper, perception and mission-completion calls. It preserves original
motion replies and exceptions, and never wraps emergency/stop handlers.
A bounded asynchronous queue writes observations to the same SQLite database
on the same host and OS account. Queue saturation, disk errors and the
5000 automatic-record cap can drop observations; this is not a safety log.
No automatic records are deleted; arrange operator-managed archival.
Mission progress/start responses can include up to three untrusted historical
matches in experience_advisory. This is advisory after the mission-state
call, not an interception of the LLM's private planning or an authorization.
Direct non-mission voice tasks still need explicit robot_retrieve_experience.
A controller ACK or pose reply is not a verified physical success.
Mission outcomes are agent-reported, not independently validated.
Asynchronous physical failures after a tool returns are not intercepted.
The observer never retries, modifies commands or acquires hardware.
Automatic observations do not capture full images or sensor snapshots.
Run offline tests before any hardware integration:
    python3 -m unittest discover -s tests -p 'test_experience_hooks.py' -v
    python3 -m unittest discover -s tests -p 'test_robot_development.py' -v


## Task lifecycle and idle planning (0.3.0)

The direct-task workflow uses robot_before_task(task, expected, optional category,
model and skill_version) before planning, then robot_after_task(task_run_id,
outcome, evidence, optional severity) on every terminal outcome, including
cancelled or unknown. The former retrieves advisory experience and opens a
persistent task run; the latter records duration and the reported outcome,
captures read-only failure context, and closes the run transactionally.
Duplicate closure returns the original result ID. After a restart, reconcile
open runs using robot_list_open_tasks; do not assume an interrupted task
succeeded. There is no global Hermes lifecycle integration for arbitrary
voice requests yet: configure the task agent to explicitly call these tools.
Existing mission start/progress and completion wrappers continue to provide
mission advisory retrieval and reported outcome recording separately.

Set ROBOT_EXPERIENCE_HOOKS=1 and ROBOT_IDLE_HOOK=1 before Hermes loads the
development plugin to enable the optional once-per-minute idle monitor.
The monitor records planning opportunities only when there are no open
tracked tasks, the mission is completed/cancelled or empty, the battery
reading is fresh and above 20%, and observed activity has been quiet for
five minutes. Unknown mission state is not eligible. The cooldown is 15
minutes, with a cap of 1000 idle records. No automatic physical work, model
invocation, agent wakeup, spending or code deployment occurs. Lack of
observed activity is NOT verified physical stillness. Other processes,
manual control and untracked tasks may be active. The result must never
serve as a movement authorization. The same eligibility check can be called
explicitly with robot_on_idle, and recorded proposals can be listed with
robot_list_development_records(kind="robot_on_idle").
Both environment switches default off; explicit lifecycle tools are available
when the plugin is enabled. No controller code or firmware changed here.
