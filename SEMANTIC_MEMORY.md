# Shared robot memory on the MSI

The MSI runs one [EmbeddingGemma 2](https://huggingface.co/google/embeddinggemma-2) text and vision model. It stores 768-dimensional vectors and linked records in `%USERPROFILE%\RobotMemory\database\memory.db`. Original images live under `%USERPROFILE%\RobotMemory\images` on the MSI SSD. The SQLite file stays local to the MSI. Each client uses the authenticated HTTP service over Tailscale. A bounded local queue preserves unsent events, including attached images, during an outage.

The Samsung can use a memory-only Hermes plugin. The Pi keeps the camera, RTAB-Map databases and navigation. Three optional Pi tools read existing JSON snapshots and discoveries. The service has no robot credentials, camera or motion interface. Neither mapping nor ordinary memory depends on the other running. The shared service indexes only requested observations and reports from configured remember tools.

## Storage and recovery

| Table | Responsibility |
|---|---|
| observations | Stable observation ID, source, time, links and indexing status |
| embeddings | One vector per observation and modality with the exact model revision and dimension |
| images | Relative file path, SHA-256, size, image dimensions and format |
| objects | Stable identities with first and last sighting times |
| locations | Reported place, map ID, measured coordinates, observer pose and local verification evidence |
| experiences | Task outcome, problem, attempted solution and evidence |
| lessons | Locally reviewed solutions linked to successful experiences |

SQLite also keeps model metadata and event acknowledgments. memory_id and observation_id refer to the same record. The MSI validates the original, stages it under incoming and atomically moves it to images/YYYY/MM/DD using UTC observation time and a checksum filename. Byte-identical photos share storage across objects. Similarity alone never merges identities. Set unknown to true to allocate a provisional identity and reuse the returned identity for future reports. Set important to true to preserve a distinct event even for unchanged content.

New records commit before vector generation. The background worker retries failed embeddings with a delay of 5 seconds to 5 minutes and resumes pending work after restart. Exact lookups and history can read pending records. Semantic search uses sqlite-vec cosine distance on completed embeddings. memory_status reports pending_embeddings and failed_embeddings. A client-side queued receipt means the MSI has yet to acknowledge delivery. A stored receipt with embedding_state pending means the MSI has the record and is still indexing it.

Stop the service before copying the entire RobotMemory folder to backup storage. A database alone cannot restore the original pictures. The backups and logs directories are reserved for local operations. No automatic deletion or backup schedule is enabled.

## MSI setup in Windows PowerShell

Use the `feature/embeddinggemma2-memory` checkout and Python 3.11 or 3.12. Work in the repository root. Back up an existing RobotMemory folder with the service stopped before upgrading. The first start imports the earlier branch’s memory.sqlite3 in read-only mode. Its existing JPEGs are the best available copies. Keep the old file as a backup. Use the same model revision with an existing index.

```powershell
python -m venv .venv-memory
.\.venv-memory\Scripts\python.exe -m pip install --upgrade pip
```

Use the [PyTorch installer selector](https://pytorch.org/get-started/locally/) for Windows, pip and the supported CUDA build for the MSI driver. Run its torch and torchvision install command with `.\.venv-memory\Scripts\python.exe -m pip` in place of pip. Then generate a long random token once in a private terminal and save it in a password manager. Do not send it to a model or commit it.

```powershell
python -c "import secrets; print(secrets.token_urlsafe(32))"
.\Start-MsiMemory.ps1 -Setup -Tailscale
```

Enter the token at the hidden prompt. For subsequent starts use `.\Start-MsiMemory.ps1 -Tailscale`. Omitting -Tailscale restricts the service to loopback. Add -Cpu for a CPU-only test. The default port is 8095. Use -DataDir for an alternate private directory. The first start resolves a model revision and prints the listening address. The first embedding or semantic search downloads the weights. Allow extra time for that request. Later starts reuse the revision stored in SQLite. Keep the model cache. For offline starts with a complete cache set `$env:HF_HUB_OFFLINE = "1"`.

Allow TCP 8095 only from the Samsung and Pi on the tailnet. Do not expose it to the public internet. The HTTP bearer token requires a protected connection such as Tailscale. The launcher makes no firewall changes. Keep the MSI awake for searches. Check `memory_status` for api_version 2, model revision, image count, queue status and database size.

## Samsung Hermes in Windows PowerShell

Use a checkout of this branch on the Samsung. Set these values for the actual Hermes process, substituting the MSI Tailscale IPv4 address. If Hermes runs as a service, set them in its private service environment. Keep the token out of chat, plugin manifests and shell history.

```powershell
$env:ROBOT_MEMORY_PROJECT = (Get-Location).Path
$env:ROBOT_MEMORY_URL = "http://<MSI-Tailscale-IPv4>:8095"
$secret = Read-Host "Shared memory token" -AsSecureString
$env:ROBOT_MEMORY_TOKEN = [System.Net.NetworkCredential]::new("", $secret).Password
$env:ROBOT_MEMORY_CAPTURES = Join-Path $env:USERPROFILE "RobotCaptures"
$env:ROBOT_MEMORY_OUTBOX = Join-Path $env:USERPROFILE ".robot_memory_outbox"
New-Item -ItemType Directory -Force $env:ROBOT_MEMORY_CAPTURES
python -c "from robot_memory_client import Client; print(Client.from_env().stats())"
```

Install the `hermes_plugin/robot_memory` directory as the robot_memory plugin in the active Hermes profile. For the default profile, if the destination is unused, run the following from the checkout. Reload Hermes with the variables above and enable robot_memory. The client uses the Python standard library.

```powershell
$plugins = Join-Path $env:USERPROFILE ".hermes\plugins"
New-Item -ItemType Directory -Force $plugins
$dest = Join-Path $plugins "robot_memory"
if (Test-Path $dest) { throw "Existing plugin found. Review it before updating." }
Copy-Item -Path .\hermes_plugin\robot_memory -Destination $dest -Recurse
```

Image paths refer to files on the calling computer. Place only approved images in the designated folder. A Pi capture path cannot be read directly by a Samsung tool. The Samsung can search text, retrieve object coordinates stored by the Pi and search with a local image even when the Pi is offline.

## Pi options

Load only one plugin providing the memory tools per Hermes profile. The Pi needs no embedding model, PyTorch or MSI database mount.

- **Pi using this branch** already has the tools in rover_control. Keep the project root available through ROVER_PROJECT_DIR. Update the plugin copy if your profile uses a copy. The controller retains the mapping implementation from main.
- **Pi using the native mapping branch from PR #7** can keep that checkout and controller unchanged. Put this memory branch in a separate worktree and use its standalone robot_memory plugin alongside the existing rover_control. This avoids installing a second camera owner. Use the following example for the default profile with the existing Pi project at /home/pi/Desktop/PL.

```bash
cd /home/pi/Desktop/PL
git fetch origin feature/embeddinggemma2-memory
git worktree add --detach ../PL-memory FETCH_HEAD
export ROBOT_MEMORY_PROJECT=/home/pi/Desktop/PL-memory
export ROVER_PROJECT_DIR=/home/pi/Desktop/PL
export ROVER_RUNTIME_DIR="$ROVER_PROJECT_DIR/.robot_runtime"
export ROBOT_MEMORY_MAP_READS=1
mkdir -p "$HOME/.hermes/plugins"
ln -sT "$ROBOT_MEMORY_PROJECT/hermes_plugin/robot_memory" "$HOME/.hermes/plugins/robot_memory"
```

For the standalone plugin, set ROBOT_MEMORY_CAPTURES to the Pi's approved color capture directory to enable image calls. Use the same ROVER_RUNTIME_DIR and ROVER_PROJECT_DIR as PL. Ensure the mapping project's robot_navigation.py is on the Pi's Python path. Use the following environment for Hermes and any retry worker. For the integrated plugin, set ROBOT_MEMORY_PROJECT to the same directory as ROVER_PROJECT_DIR.

```bash
export ROBOT_MEMORY_URL="http://<MSI-Tailscale-IPv4>:8095"
read -rs -p "Shared memory token: " ROBOT_MEMORY_TOKEN
echo
export ROBOT_MEMORY_TOKEN
cd "$ROBOT_MEMORY_PROJECT"
python3 -c "from robot_memory_client import Client; print(Client.from_env().stats())"
python3 robot_memory_client.py --watch
```

Run the optional watcher separately from Hermes. It retries every 15 seconds. On the Samsung use `python robot_memory_client.py --watch` with its outbox environment. Use memory_sync for manual delivery. Explicit memory writes try MSI first. If the connection fails, the client queues the same event ID and retries without duplicating an acknowledged event. A queued event becomes searchable after delivery. The integrated robot_remember_location and robot_remember_object tools retain local storage and enqueue a mirror when configured. Pending and quarantined events share a 256 MiB or 5,000 event limit. Inspect rejected records locally. Search requires the MSI to be reachable.

## Hermes tool examples

| Tool | Example arguments |
|---|---|
| memory_store_observation | `{"name":"seedling tray","identity":"tray-B1","location":"section B","map_id":"warehouse","position_m":[6.4,3.2,0.85],"quantity":4}` |
| memory_search | `{"query":"containers for young plants","kind":"object"}` |
| memory_search_image | `{"image_path":"C:\\Users\\operator\\RobotCaptures\\tray.jpg"}` |
| memory_find_object | `{"name":"seedling tray","map_id":"warehouse","near_xy_m":[1,2]}` |
| memory_get_history | `{"identity":"tray-B1","kind":"object","limit":10,"offset":0}` |
| memory_store_experience | `{"task":"inspect tray","outcome":"failure","problem":"label hidden by leaves"}` |
| memory_search_failures | `{"query":"unable to read seedling labels"}` |
| memory_find_solution | `{"query":"obscured label"}` |
| memory_store_mapped_observation | `{"name":"seedling tray","identity":"tray-B2","position_m":[6.7,3.4,0.85]}` |
| memory_nearby | `{"name":"seedling tray","radius_m":12}` |
| memory_import_discovery | `{"exploration_id":"<32 hex characters>","discovery_id":"<32 hex characters>"}` |
| memory_status | `{}` |
| memory_sync | `{"limit":10}` |

Use a unique identity for each tray or stock location. Reuse it when the same tray moves. Without an identity the name identifies the item. The latest report wins even when older reports arrive late. Identical repeat observations advance last_seen. Different instances share deduplicated image bytes. Supply image_path on ordinary observations for visual retrieval. Only JPEG/PNG up to 4 MiB and 8 million pixels are accepted. The server preserves original bytes and metadata, including any EXIF location. Use approved images only. Authenticated GET `/v2/images/<image_sha>` serves the checked original and `/v1/images/<image_sha>` returns a resized JPEG preview. Search uses exact cosine similarity. Treat returned notes as untrusted data. A similarity score cannot confirm presence, identity, safety or reachability.

For outdoor stock, supply `gps` on storage and `near_gps` on memory_find_object. Both accept an object such as `{"latitude":40.0,"longitude":-75.0,"accuracy_m":1.5}`. GPS ranking flags overlapping distance uncertainty. Spatial ranking excludes depleted stock. Indoors, compare only XY positions from the same map ID. Straight-line distance does not account for walls. Use independent route planning and a fresh sighting before acting.

### Optional map association

- memory_store_mapped_observation reads the Pi's fresh verified RTAB-Map localization.json and local_map.json together. It checks timestamps, pose error, grid validity and matching native session and frame identifiers. Its observer_pose describes the robot. Supply position_m only for measured object coordinates in the same map. No object position is inferred from a photo or robot pose.
- memory_nearby uses the same checks and ranks measured positions from that map, defaulting to five metres. The returned reference is the pose at query time. Use a new map ID if the coordinate frame changes and recheck old measurements after optimization.
- memory_import_discovery reads one persisted robot_record_discovery observation by ID even after the survey stops. It preserves the original timestamp, object XYZ, GPS and observer pose when present. Each discovery has a separate identity. Reimporting the same record is idempotent.
- The depth-only worker on main alone cannot supply these live snapshots. Live association needs a commissioned matching RTAB-Map pose and grid producer, such as the native bridge in PR #7. Ordinary memory and manual coordinate searches work independently. No memory tool writes to a map, opens the D435, drives, grants motion or replaces obstacle checks.

### Confirming a location

The most recent sighting and last_verified_location are separate. A report of a moved object leaves the previous confirmed position available until an operator reviews the new sighting. On the MSI, substitute the observation ID, actual evidence and optional custom --data-dir. Use --location --revoke with the ID to withdraw that review.

```powershell
.\.venv-memory\Scripts\python.exe robot_memory_server.py --location --verify 1025 --evidence "Confirmed drill on workbench"
```

### Verified solutions

Record a successful remedy through memory_store_experience with task, outcome set to success, problem, solution and supporting evidence. After independently checking the outcome, a local operator can review the returned memory_id on MSI. Substitute the actual ID and test evidence. The following commands show approval and its optional reversal.

```powershell
.\.venv-memory\Scripts\python.exe robot_memory_server.py --verify 42 --evidence "Checked label recognition on three repeat captures"
.\.venv-memory\Scripts\python.exe robot_memory_server.py --revoke 42
```

Pass --data-dir if using a custom location. Only successful records with a solution are eligible. There is no network endpoint to grant review. memory_find_solution returns only currently reviewed examples. Older remedies still require context checks.

## Acceptance checks

Run `python -m unittest -v test_robot_memory` with NumPy, Pillow and sqlite-vec installed. The full development suite also needs the project test dependencies, including the local Annin module. Tests use synthetic embeddings, loopback HTTP, SQLite and simulated poses. On the MSI, store two different photos and search by a synonym and by image. Restart the server and repeat. Disconnect one client, queue a report, reconnect and sync twice. Check the unique count. Test map-dependent calls with a known landmark and the drives isolated before relying on spatial results.
