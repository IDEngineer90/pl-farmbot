# EmbeddingGemma 2: shared meaningful memory (no ROS / RTAB-Map dependency)

Run a single native text+vision (440M) EmbeddingGemma 2 model on MSI.
The Pi keeps its existing controller, camera and symbolic records. A
separate durable outbox delivers only explicit meaningful observations.
No continuous capture, automatic driving, pose estimation, model training,
or firmware changes are introduced.

## 1. MSI, Windows PowerShell

In a clean checkout of this feature branch on MSI. Use a Python 3.11+
environment with CUDA-enabled PyTorch (see https://pytorch.org/get-started/locally/).
For an RTX 4090, choose the current supported CUDA Windows wheel. Example:
 
```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install --upgrade pip
# Install CUDA-enabled torch/torchvision into this venv using the PyTorch selector.
.\.venv\Scripts\python.exe -m pip install -r requirements-memory.txt
.\.venv\Scripts\python.exe -c "import torch; print(torch.cuda.is_available()); print(torch.cuda.get_device_name(0) if torch.cuda.is_available() else 'CPU')"
```

The server needs a private network address (LAN or Tailscale) and a shared
secret. Generate a secret once, keep it privately, and use the identical
value on Pi. Never put it in Git, Hermes prompts, chat, or tool arguments.
In PowerShell set `$env:ROBOT_MEMORY_TOKEN` to that secret. Generate one
locally with `python -c "import secrets; print(secrets.token_urlsafe(32))"`.

```powershell
$env:ROBOT_MEMORY_TOKEN = "<your-private-secret>"
# Pin the downloaded model revision so restarts use the same embeddings.
$revision = & .\.venv\Scripts\python.exe -c "from huggingface_hub import model_info; print(model_info('google/embeddinggemma-2').sha)"
# Replace the example IP with your MSI's actual private IPv4 address.
.\.venv\Scripts\python.exe robot_memory_server.py --bind 10.70.177.108 --port 8095 --data-dir "$env:USERPROFILE\RobotMemory" --device cuda --revision $revision
```

The first model load downloads model weights. Keep the pinned revision
for subsequent runs, especially offline; a changed model/index will be
rejected rather than silently mixing vector spaces. If CUDA is unavailable
use `--device cpu` for a slower commissioning test. The model API follows
[Google's developer guide](https://developers.googleblog.com/embeddinggemma-2-the-developer-guide/).

The server defaults to loopback if no bind is specified. Restrict Windows
Firewall inbound TCP port 8095 to the Pi's private address; do not forward
it to the public internet. HTTP with a bearer token is **not encrypted**;
use a trusted private network such as Tailscale (or a locally configured
HTTPS reverse proxy). Auth applies to every endpoint including images and
health. For first local testing use `--bind 127.0.0.1`. Keep MSI awake when
the robot needs live memory. Back up the data directory while the service
is stopped.

## 2. Pi

Before switching branches, inspect `git status` and preserve local changes
and your hardware configuration. Use the existing project directory (with
the local, untracked Annin Robotics dependency); don't overwrite it with
a fresh clone or replace the camera owner. In the project:

```sh
cd /home/pi/Desktop/PL
git fetch origin feature/embeddinggemma2-memory
git switch -c feature/embeddinggemma2-memory --track origin/feature/embeddinggemma2-memory
```

If the local feature branch already exists, switch to it instead.
If your Hermes plugin is installed as a separate copy, update only that
copy from this branch after backing it up (if it is a symlink, leave the
link in place). Ensure the new project-root `robot_memory_client.py` is
available via `ROVER_PROJECT_DIR`.

Set the following for **both** the actual Hermes process and the outbox
worker (not just an unrelated terminal). If Hermes runs as a service,
configure the environment in the service's private environment file and
restart that service. Do not add the secret to the plugin manifest.

```sh
export ROVER_PROJECT_DIR=/home/pi/Desktop/PL
export ROBOT_MEMORY_URL=http://10.70.177.108:8095
# Read token without echoing it or placing it in shell command history:
read -rs -p "Memory token: " ROBOT_MEMORY_TOKEN; echo
export ROBOT_MEMORY_TOKEN
```

Check MSI from Pi:

```sh
curl --fail --max-time 10 -H "Authorization: Bearer $ROBOT_MEMORY_TOKEN" "$ROBOT_MEMORY_URL/health"
```

Run a background synchronizer separately from the robot controller and
Hermes, with the same environment/runtime dir:

```sh
cd "$ROVER_PROJECT_DIR"
python3 robot_memory_client.py --watch
```

This retries queued **events** every 15 seconds; it does not take photos.
For one synchronization pass omit `--watch`. The Pi client is stdlib-only;
do not install torch or the embedding model on Pi. Existing `robot_remember_*`
tools work without the service, and report local queue status when enabled.
The outbox keeps the exact accepted event/image bytes over restarts and
uses idempotent server acknowledgements. It refuses further observations
at 256 MiB or 5,000 queued/rejected events rather than silently dropping
data. Transient failures retain pending data; HTTP 400 events are preserved
in the `rejected` table for operator inspection (not silently retried).
`robot_memory_stats` reports both counts.

## 3. Use with Hermes

Only save meaningful discoveries and changed observations. The new tools
make no camera calls; first use an existing authorized capture, ideally
while stationary, and provide its **color** image path from
`platform_capture_image` or `robot_log_event`. No arbitrary path reads.

- `robot_remember_location(name="workshop entrance", note="door beside charging station", image_path=<color path>)`
- `robot_remember_object(object="red wrench", location="workshop shelf", note="second shelf", image_path=<color path>)`
- `robot_memory_store(kind="landmark",name="blue doorway",location="warehouse entrance",note="doorway into storage",image_path=<color path>)`
- `robot_memory_store(kind="failure",name="J2 homing incident",note="recorded symptom and verified correction")`
- `robot_memory_sync(limit=5)`: send queued events if the worker is not running.
- `robot_find_object(object="spanner",semantic_search=true)`: local exact result stays separate; semantic alternatives are advisory.
- `robot_memory_search(query="tool used to tighten bolts",kind="object",limit=5)`: text and image retrieval.
- `robot_memory_recognize_place(image_path=<color path>,limit=5)`: visual candidates; no pose/geometric verification.
- `robot_memory_stats()`: queue, image count, index and database size.

Use explicit distinct `identity` values with `robot_memory_store` for
different instances with the same object name. Reuse identity when that
same object has moved. The default search selects the latest observation
per identity; `include_history=true` searches historical observations.
Exact duplicate content for the same identity, location, description
and image updates last-seen time; duplicate image bytes are shared even
between different identities. Out-of-order older observations cannot
supersede newer ones. Semantic similarity is **not** a confidence score;
similar-looking objects/rooms are not automatically merged. Different
angles and meaningful changes can be preserved.

No automatic periodic storage or semantic novelty threshold is enabled.
The agent/operator decides which observations matter. Old local records
are not automatically backfilled; explicitly re-save valuable ones.
The SQLite DB stores normalized embeddings + compressed representative
images, strips image metadata, and uses exact vector search (initially
appropriate for a modest memory corpus; benchmark before scaling).
The server exposes authenticated `GET /v1/images/<image_sha>` if an
operator needs to inspect a retrieved image. No image is returned by
default during search. Keep images private and avoid capturing people or
sensitive items without appropriate authorization.

## 4. Test and limitations

```sh
python -m unittest -v test_robot_memory
```

These integration tests use a deterministic fake embedder and real SQLite
and loopback HTTP, with no CUDA, network model download or physical
hardware. On MSI, commission the real model: save one color photo with a
known object and another with a different object, sync, search using a
synonym, inspect candidates, and retry after restarting the service. Then
disconnect the network and verify that queued events arrive exactly once
after reconnection. Measure real GPU/RAM use and retrieval quality before
using it routinely.

The semantic service is not a SLAM system. It does not output geometric
coordinates or modify the existing `local_map.json` / `localization.json`
contracts. Retrieval cannot authorize motion; independently verify a
location, current object visibility and clearance. RTAB-Map can later
associate memories with verified keyframes without replacing this service.
