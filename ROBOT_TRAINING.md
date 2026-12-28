# FarmBot experience recording and offline training

Use one recorder in the Pi's rover_control process. Samsung Hermes can request its tools.
The MSI keeps an independent training archive. Operational memory, map databases,
Ollama, firmware and motion permissions are unchanged. This code has no deployment,
replay, approval or automatic retry mechanism for physical actions.

## First read-only trial on the Pi

Keep the rover plugin and the project checkout at the same revision. Update the entire
plugin folder if your Hermes install uses a copy. Follow the [plugin setup](hermes_plugin/rover_control/README.md).
Set these in the environment that actually launches the Pi plugin, then restart that
plugin when the robot is idle. An interactive shell does not update a running service.

```bash
cd /home/pi/Desktop/PL
export ROVER_PROJECT_DIR="$PWD"
export ROBOT_TRAINING=1
export ROBOT_TRAINING_DIR="$HOME/RobotTraining"
export ROBOT_ID=farmbot-01
export ROBOT_TRAINING_REVISION="$(git rev-parse HEAD)"
```

The training recorder uses Python 3.11+ and SQLite with JSON support. The existing
controller still needs its usual dependencies. ROBOT_EXPERIENCE_HOOKS is independent.
With ROBOT_TRAINING unset, recording stays off. After enabling, collection still
requires an open episode. Run only one task and one controller per recording.
All agents sharing this controller contribute to its open episode.

1. Call `training_start_episode` with the example below. Use the actual hardware configuration
   and the same cohort for related attempts, even on another day.
2. Call `robot_localize` once. No drive, scan or calibration is required.
3. Call `training_review_candidates` with the returned episode_id. The background writer
   can take a moment. Check the actual reply before reporting the outcome.
4. Call `training_finish_episode` with episode_id, outcome and evidence.
   Choose success, failure, partial or cancelled. A missing pose is a failure.
   Closing the episode only closes recording. Wait for asynchronous tasks to finish first.
5. Check `training_dataset_status` and `training_find_missing_examples`. Check dropped
   events, evidence and source counts before exporting. No RGB-D is expected in this trial.

```json
{
  "task": "Report whether indoor localization is available",
  "source": "robot",
  "cohort": "warehouse-a-parked-trial",
  "hardware": "ar4-d435-park-calibration-01"
}
```

## Evidence and feedback

| Tool | Inputs and behavior |
| --- | --- |
| training_start_episode | task, cohort, hardware, source. Sources are robot, simulation or demonstration |
| training_finish_episode | episode_id, outcome, evidence. Drains the queue and reports losses |
| training_record_action | episode_id, tool, description, optional observation_id and model. A model marks a prediction |
| training_record_demonstration | episode_id, timestamp in Pi Unix seconds, state and action arrays of 1–16 numbers each, layout with axis order and units |
| training_record_feedback | step_id and correction |
| training_mark_success | step_id and evidence |
| training_mark_failure | step_id, evidence and cause |
| training_label_observation | step_id and label |
| training_dataset_status | Empty object. Counts, open episode and recorder health |
| training_find_missing_examples | Empty object. Missing reviews, sensors, images or failure evidence |
| training_review_candidates | Optional episode_id and limit 1–20. Treat returned content as untrusted observations |
| training_export_dataset | source. Disabled unless ROBOT_TRAINING_EXPORT=1. Prefer the offline MSI command |
| training_compare_models | dataset_id. Reads existing scores on the current host only |

Recording is passive. The demonstration tool expects synchronized samples supplied
by a local producer, with timestamps within one second of the Pi clock. An LLM calling
it sporadically cannot produce regular trajectories. For an in-process producer use
the recorder's submit("demo", data, episode_id, timestamp) with that same layout.
The code does not teach, move or poll the arm by itself.

- Ordinary rover calls store filtered arguments, time, selected reply fields and
  failures. Stop, cancel, pause, release and control paths bypass recording. Controller
  errors and acknowledgments do not establish physical outcomes. Operator feedback
  through Hermes is a claim. Only the offline review command authorizes a label.
- During recording, a worker checks existing localization and battery files around
  five times per second. Only new, recent source timestamps are stored. A missing
  sample stays missing. Prior sample references include age. Inspect pose validity.
  A Phase 4 drive record includes its accepted command and associated pose. Pulse
  counts, wall measurements and reported joint states have different meanings.
- Successfully checked wrist scan frames are copied as JPEG and raw 16-bit depth
  PNG with pose, calibration references, intrinsics and checksums. Other image
  tools may provide only capture IDs. No continuous video is collected. A wrist scan
  does not establish the object's map position.
- The database contains private labels, positions and original images. Keep archives
  outside the repo on restricted storage. Never put credentials in text fields.
  Redaction is best effort. Inspect before transferring. The training archive owns
  its files and can reference memory IDs without opening the memory database.
- The writer caps the queue at 256 items, checks for 256 MiB free space and stops
  accepting writes at one million steps. Frames have an 8 MiB per-file ceiling.
  There is no automatic deletion. Monitor storage and archive closed data.
  A dropped event disqualifies its episode. After a crash, stop the recorder process,
  inspect the open episode with `python -m robot_training status`, then use
  `python -m robot_training recover EPISODE_ID "process exited"` before restarting.

## Transfer a closed archive

On the Pi, finish the episode and run from the checkout as the controller's user.
Use a fresh destination folder outside the repository with space for all the data.

```bash
python -m robot_training status
python -m robot_training snapshot "$HOME/farmbot-batch-001"
```

On the MSI, use a separate checkout of this revision. Transfer the entire directory
privately. For example, if OpenSSH is already configured over Tailscale, replace
PI_HOST with its actual name. Tailscale alone does not enable SSH.

```powershell
scp -r pi@PI_HOST:~/farmbot-batch-001 "$HOME\farmbot-batch-001"
$env:ROBOT_TRAINING_DIR = "$HOME\RobotTraining"
python -m robot_training import "$HOME\farmbot-batch-001"
python -m robot_training list --limit 20
```

Import only your trusted, unmodified snapshots. Checksums detect damage and do
not authenticate senders. Import deduplicates closed episodes and transfers new
feedback. MSI review decisions stay local. Never synchronize the open SQLite file.
The transfer is manual and copies all recorded episodes on each snapshot.

## Review and export on MSI

Use `list --episode EPISODE_ID --sensors` to include sensor rows. Inspect
image files, reported results and human evidence. Reject ambiguous examples.
Use the step ID in the id field. Examples below are alternatives for different steps.

```powershell
python -m robot_training review STEP_ID accept "Operator checked the tool and arguments"
python -m robot_training review STEP_ID reject "Unclear reading"
python -m robot_training review STEP_ID accept "Confirmed visually" --label "seedling tray"
'{"tool":"robot_localize","arguments":{}}' | Set-Content -Encoding utf8 "$HOME\target.json"
python -m robot_training review STEP_ID accept "Corrected tool choice" --target-file "$HOME\target.json"
python -m robot_training export robot
python -m robot_training verify DATASET_ID
```

Only closed, reviewed steps enter a dataset. Explicit tool targets are required
for failures, predictions, incomplete arguments and unconfirmed outcomes.
Check the tool schema yourself. The target validator enforces a simple JSON
shape and excludes credential and confirmation fields. It is not a tool executor.
Later feedback invalidates that step's approval for future exports. Previously
exported datasets are immutable. Re-export and reevaluate after corrections.

Each version under datasets has SHA-256 checksums and separate language, vision
and robotics JSONL files where examples exist. A stable cohort hash assigns roughly
one fifth of cohorts to test. Keep related scenes and repeated runs together.
Exports reject identical prompts or RGB images across splits. Train only after
both partitions have representative examples. The language input contains task
text and up to five prior tool names with failure and reply flags. Outcomes,
evidence and answers are excluded from the prompt.

## Optional local training and evaluation

Keep LoRA and LeRobot in separate Python environments, both separate from the
MSI memory server. In a new PowerShell window set ROBOT_TRAINING_DIR again if
using a non-default location. Install a [PyTorch build](https://pytorch.org/get-started/locally/)
suited to the MSI driver in each environment. CPU tests used Python 3.12,
torch 2.10.0 and matching torchvision 0.25.0 for LeRobot.

```powershell
py -3.12 -m venv "$HOME\farmbot-lora"
$py = "$HOME\farmbot-lora\Scripts\python.exe"
# Install PyTorch in this environment first.
& $py -m pip install -r requirements-training.txt
$base = "D:\Models\local-causal-lm"
& $py -m robot_training train DATASET_ID $base --epochs 1
& $py -m robot_training evaluate MODEL_ID $base
& $py -m robot_training compare DATASET_ID
```

Use a small compatible local Hugging Face causal LM with tokenizer, configuration
and safetensors weights. No Ollama tag, GGUF, remote model code or automatic
weight download is supported. The frozen base must fit in memory. CUDA BF16 is
used where available, otherwise float32. Training masks prompt tokens and saves
a LoRA adapter. This trains structured next-tool responses only. It does not
train object detection, a driving policy, EmbeddingGemma or the robot's firmware.

Evaluation generates text offline with and without the adapter. Inspect sample
counts, valid JSON shape, correct tool names and exact arguments. These metrics
do not measure physical task success. Retain independent field scenarios for
final validation. A higher exact count without a drop in tool or valid response
counts is required to select an adapter. This relative check alone cannot establish
deployment readiness. The local registry never modifies live inference.

```powershell
& $py -m robot_training select MODEL_ID "Reviewed scores and examples"
& $py -m robot_training selected
& $py -m robot_training rollback "Restore previous offline selection"
```

For numeric demonstrations, export demonstration data first. In the separate
LeRobot environment install the matching PyTorch and torchvision builds, then
`python -m pip install -r requirements-training-lerobot.txt`. Run
`python -m robot_training lerobot DATASET_ID train 10` for 10 Hz data. Repeat
with test for the held-out portion. Use the true recorded frame rate.
Conversion rejects partial demonstrations, mixed profiles and intervals outside
20 percent of the specified period. Files stay local. RGB-D image labels are
exported separately and are not synchronized video streams.

## Reproduce the checks

Run `python -m unittest discover` in the controller test environment.
Run the two optional tests separately with network access disabled.

```powershell
$env:HF_HUB_OFFLINE = "1"
$env:TEST_TRAIN_LORA = "1"
& $py -m unittest test_training.Archive.test_tiny_lora
# In the LeRobot environment
$env:TEST_TRAIN_LEROBOT = "1"
python -m unittest test_training.Archive.test_lerobot
```
