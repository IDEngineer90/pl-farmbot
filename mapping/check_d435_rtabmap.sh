#!/usr/bin/env bash
# Standalone Pi 5 desktop diagnostics. Safe to copy this one file to the Desktop.
set -u -o pipefail
export LC_ALL=C

usage() {
    echo "Usage: bash $0 [--power | --launch | --help]"
    echo "Default: check power, RTAB-Map and D435 with all camera apps closed."
    echo "--power: check only Pi power and temperature, even during mapping."
    echo "--launch: check first, then open the standalone GUI on the Pi desktop."
}

if (( $# > 1 )); then usage >&2; exit 2; fi
mode=${1:-check}
case "$mode" in
    check|--power|--launch) ;;
    --help|-h) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
esac

failures=0
fail() { echo "FAIL  $*" >&2; (( failures+=1 )); }
warn() { echo "WARN  $*" >&2; }

check_power() {
    local report flags mask label temp
    local labels=("undervoltage" "ARM frequency capped" "throttling" "soft temperature limit")
    if ! report=$(vcgencmd get_throttled) || [[ ! $report =~ ^throttled=(0x[0-9a-fA-F]{1,8})$ ]]; then
        fail "Cannot read Pi throttling flags. Check vcgencmd and user permissions."
    else
        flags=${BASH_REMATCH[1]}
        echo "Pi    $report"
        mask=1
        for label in "${labels[@]}"; do
            if (( flags & mask )); then fail "Active $label"; fi
            if (( flags & (mask << 16) )); then warn "Since boot: $label"; fi
            (( mask <<= 1 ))
        done
        if (( flags != 0 )); then
            echo "Check supply and cooling. Require 0x0 under load before firmware work."
        fi
    fi
    if temp=$(vcgencmd measure_temp); then echo "Pi    $temp"; fi
}

check_install() {
    local version libs core rs cache
    if version=$(pkg-config --modversion realsense2 2>/dev/null); then
        echo "SDK   librealsense $version (reported baseline 2.56.5)"
    else
        warn "No realsense2 pkg-config entry. Check /usr/local/lib/pkgconfig."
    fi
    if cache=$(ldconfig -p 2>/dev/null); then
        local dirs
        dirs=$(awk '/^[[:space:]]*librealsense2\.so/ {sub(/\/[^/]+$/, "", $NF); print $NF}' <<< "$cache" | sort -u)
        if [[ $dirs == *$'\n'* ]]; then warn "Multiple librealsense directories: $dirs"; fi
    fi
    if [[ -z $gui ]]; then fail "rtabmap executable missing from PATH"; return; fi
    echo "GUI   $gui"
    if ! libs=$(ldd "$gui" 2>&1); then fail "Cannot inspect RTAB-Map dependencies"; return; fi
    if [[ $libs == *"not found"* ]]; then
        fail "Unresolved shared libraries. Inspect ldd $gui"
        return
    fi
    core=$(awk '$1 ~ /^librtabmap_core\.so/ && $2=="=>" {print $3; exit}' <<< "$libs")
    if [[ -z $core ]]; then fail "Cannot identify the shared RTAB-Map core"; return; fi
    echo "Core  $core"
    # Inspect the actual core resolved by this executable, not a stale installation.
    if ! rs=$(ldd "$core" | awk '$1 ~ /^librealsense2\.so/ && $2=="=>" {print $3}') || [[ $rs != /* ]]; then
        fail "RTAB-Map core lacks a resolved RealSense2 dependency. Check WITH_REALSENSE2."
    else
        echo "SDK   $rs"
    fi
}

check_camera() {
    local status output
    # Best effort only. Do not close, kill or reconfigure another camera owner.
    pgrep -f '(^|/)(rtabmap|realsense-viewer)([[:space:]]|$)|(^|[[:space:]/])PL3\.7\.py([[:space:]]|$)' >/dev/null
    status=$?
    if (( status == 0 )); then
        fail "Close RTAB-Map, RealSense Viewer and PL3.7.py before probing the D435."
        return
    elif (( status != 1 )); then
        fail "Could not check for camera owners with pgrep."
        return
    fi
    if ! output=$(timeout -k 2s 15s rs-enumerate-devices); then
        fail "Camera enumeration failed. Check the cable, permissions, udev rules and SDK tools."
        return
    fi
    # Parse complete records. Keep each camera's model, USB and firmware together.
    awk '
        function report() {
            if (toupper(model) !~ /(^|[[:space:]])D435([[:space:]]|$)/) return
            ++count
            print "D435  " model " | USB " (usb ? usb : "unknown") " | firmware " (fw ? fw : "unknown")
            if (usb !~ /^3([.][0-9]+)?$/) {
                print "FAIL  D435 needs a confirmed USB 3.x connection. Check port and cable." > "/dev/stderr"
                bad=1
            }
            if (recommended && recommended != fw)
                print "WARN  SDK recommends firmware " recommended ". Review only after stable power." > "/dev/stderr"
        }
        {
            sep=index($0,":")
            if (!sep) next
            key=tolower(substr($0,1,sep-1))
            gsub(/[[:space:]]/,"",key)
            value=substr($0,sep+1)
            gsub(/^[[:space:]]+|[[:space:]]+$/,"",value)
            if (key=="name") {report(); model=value; usb=fw=recommended=""}
            if (key=="usbtypedescriptor") usb=value
            if (key=="firmwareversion") fw=value
            if (key=="recommendedfirmwareversion") recommended=value
        }
        END {
            report()
            if (!count) print "FAIL  No D435 accessible. Check USB, permissions and udev rules." > "/dev/stderr"
            if (count>1) print "WARN  Multiple D435 cameras. Verify the selected device in the GUI." > "/dev/stderr"
            exit (!count || bad)
        }
    ' <<< "$output" || fail "D435 preflight incomplete"
}

check_power
if [[ $mode != --power ]]; then
    gui=$(type -P rtabmap || true)
    check_install
    check_camera
fi
if (( failures )); then exit 1; fi
if [[ $mode == --launch ]]; then
    if [[ -z ${DISPLAY:-} ]]; then
        echo "Open a terminal on the Pi desktop or VNC display for xcb." >&2
        exit 1
    fi
    unset MESA_GL_VERSION_OVERRIDE
    export LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=2 QT_QPA_PLATFORM=xcb NO_AT_BRIDGE=1
    echo "Confirm RealSense D400, IR + depth, emitter off, 640x480 at 30 Hz."
    exec "$gui"
fi
