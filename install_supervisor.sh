#!/usr/bin/env bash
# Install only the Pi supervisor in this account. No controller or firmware changes.
set -euo pipefail
cd -- "$(dirname -- "$0")"
project="$(pwd -P)"
python_bin="${PYTHON:-$project/.venv/bin/python3}"
if [[ ! -x "$python_bin" ]]; then python_bin="$(command -v python3)"; fi
runtime="${ROVER_RUNTIME_DIR:-$project/.robot_runtime}"
for value in "$python_bin" "$runtime" "$project"; do
    [[ "$value" =~ ^/[a-zA-Z0-9_.+/-]+$ ]] || { echo "Use absolute paths without spaces or special characters" >&2; exit 1; }
done
[[ "$(id -u)" != 0 ]] || { echo "Run as the Pi controller user, without sudo" >&2; exit 1; }
"$python_bin" -c 'import robot_supervisor'
user_dir="${XDG_CONFIG_HOME:-$HOME/.config}/systemd/user"
unit=robot-supervisor.service
systemctl --user show-environment >/dev/null
install -Dm644 "$unit" "$user_dir/$unit"
mkdir -p "$user_dir/$unit.d"
cat >"$user_dir/$unit.d/paths.conf" <<EOF
[Service]
WorkingDirectory=$project
Environment=ROVER_PROJECT_DIR=$project
Environment=ROVER_RUNTIME_DIR=$runtime
ExecStart=
ExecStart=$python_bin robot_supervisor.py serve
EOF
systemctl --user daemon-reload
systemctl --user enable "$unit"
systemctl --user restart "$unit"
export ROVER_PROJECT_DIR="$project" ROVER_RUNTIME_DIR="$runtime"
for attempt in {1..15}; do
    if [[ -S "$runtime/supervisor/control.sock" ]] && "$python_bin" robot_supervisor.py robot_self_check; then
        exit 0
    fi
    sleep 1
done
echo "Inspect journalctl --user -u $unit -n 30" >&2
exit 1
