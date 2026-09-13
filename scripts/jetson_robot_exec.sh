#!/usr/bin/env bash
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: jetson_robot_exec.sh [devices...] -- COMMAND [ARG...]

Device flags (only requested devices are exposed to the container):
  --gemini          Gemini 335 raw USB device and all of its V4L nodes
  --white           white-arm/base controller (USB serial 5B3D040988)
  --black           black-arm/head controller (USB serial 5B3D043224)
  --ports-readonly  both controller nodes with read-only device permission
  --calibration-write
                    mount the LeRobot calibration directory read-write
                    (default is read-only; use only for an explicit calibration update)
  --host-network    share the Jetson network namespace (for inbound services)
  --wrist-a         wrist camera at physical USB path 2.4.1, index0
  --wrist-b         wrist camera at physical USB path 2.4.3, index0
  --interactive     attach the current SSH terminal to Docker (for keyboard/input tools)
  --x11             forward a container GUI to the SSH client's X11 display (no hardware implied)
  --session-role NAME
                    label this session for scoped stop commands (internal use)

Examples:
  ./scripts/jetson_robot_exec.sh --ports-readonly -- python3 tools/portutil.py
  ./scripts/jetson_robot_exec.sh --gemini -- python3 tools/orbbec_rgbd_snapshot.py --samples 5 --output /data/tmp/rgb.jpg

Each physical device has its own non-blocking host lock. Commands using
different devices may run together; commands sharing a camera or controller
remain mutually exclusive. White-arm joints and base wheels intentionally
share the white-board lock because they use the same serial port.
EOF
}

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
image_name="${FORESTBRIDGE_IMAGE:-forestbridge-xlerobot:jp62}"
data_root="${FORESTBRIDGE_DATA_ROOT:-/home/jetsonl7/robot-data}"
calibration_root="${FORESTBRIDGE_CALIBRATION_ROOT:-/home/jetsonl7/.cache/huggingface/lerobot/calibration}"
lock_dir="${FORESTBRIDGE_HARDWARE_LOCK_DIR:-/tmp/forestbridge-xlerobot-locks}"

device_args=()
requested_resources=()
interactive_args=()
x11_args=()
network_args=()
session_role="general"
relay_env_args=()
calibration_mount="type=bind,src=$calibration_root,dst=/root/.cache/huggingface/lerobot/calibration,readonly"

request_resource() {
  local resource="$1"
  local existing
  for existing in "${requested_resources[@]:-}"; do
    [[ "$existing" == "$resource" ]] && return 0
  done
  requested_resources+=("$resource")
}

for relay_variable in \
  FORESTBRIDGE_RELAY_URL \
  FORESTBRIDGE_ROBOT_TOKEN \
  FORESTBRIDGE_TASK_PREVIEW \
  FORESTBRIDGE_DEMO_ARMED; do
  if [[ -n "${!relay_variable:-}" ]]; then
    relay_env_args+=(--env "$relay_variable")
  fi
done

resolve_board() {
  local serial="$1"
  local mode="${2:-rw}"
  local resource="$3"
  local link="/dev/serial/by-id/usb-1a86_USB_Single_Serial_${serial}-if00"
  local target
  [[ -e "$link" ]] || { echo "Missing controller $serial ($link)" >&2; exit 2; }
  target="$(readlink -f "$link")"
  device_args+=(--device "$target:$target:$mode")
  request_resource "$resource"
}

resolve_wrist() {
  local usb_port="$1"
  local link
  link="$(compgen -G "/dev/v4l/by-path/*usb-0:${usb_port}:1.0-video-index0" | head -n 1 || true)"
  [[ -n "$link" && -e "$link" ]] || { echo "Missing wrist camera at USB path $usb_port" >&2; exit 2; }
  local target
  target="$(readlink -f "$link")"
  device_args+=(--device "$target:/dev/wrist-${usb_port//./-}:rw")
  request_resource "wrist-${usb_port//./-}"
}

resolve_gemini() {
  local row bus dev usb_node node vendor
  row="$(lsusb -d 2bc5:0800)"
  [[ "$(printf '%s\n' "$row" | sed '/^$/d' | wc -l)" -eq 1 ]] || {
    echo "Expected exactly one Gemini 335 (2bc5:0800), got: $row" >&2
    exit 2
  }
  bus="$(awk '{print $2}' <<<"$row")"
  dev="$(awk '{gsub(":", "", $4); print $4}' <<<"$row")"
  usb_node="/dev/bus/usb/$bus/$dev"
  [[ -e "$usb_node" ]] || { echo "Missing Gemini USB node $usb_node" >&2; exit 2; }
  device_args+=(--device "$usb_node:$usb_node:rw")
  request_resource gemini

  for node in /dev/video*; do
    [[ -e "$node" ]] || continue
    vendor="$(udevadm info -q property -n "$node" 2>/dev/null | sed -n 's/^ID_VENDOR_ID=//p')"
    if [[ "$vendor" == "2bc5" ]]; then
      device_args+=(--device "$node:$node:rw")
    fi
  done
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --gemini) resolve_gemini; shift ;;
    --white) resolve_board 5B3D040988 rw white; shift ;;
    --black) resolve_board 5B3D043224 rw black; shift ;;
    --ports-readonly)
      resolve_board 5B3D040988 r white
      resolve_board 5B3D043224 r black
      shift
      ;;
    --calibration-write)
      calibration_mount="type=bind,src=$calibration_root,dst=/root/.cache/huggingface/lerobot/calibration"
      shift
      ;;
    --wrist-a) resolve_wrist 2.4.1; shift ;;
    --wrist-b) resolve_wrist 2.4.3; shift ;;
    --interactive) interactive_args=(-i -t); shift ;;
    --host-network) network_args=(--network host); shift ;;
    --x11)
      [[ -n "${DISPLAY:-}" ]] || {
        echo "--x11 requires an SSH session with X11 forwarding (reconnect with: ssh -Y ...)." >&2
        exit 2
      }
      xauthority_path="${XAUTHORITY:-$HOME/.Xauthority}"
      [[ -r "$xauthority_path" ]] || {
        echo "--x11 cannot read Xauthority file: $xauthority_path" >&2
        exit 2
      }
      # SSH's X11 proxy listens on the Jetson loopback interface. Host networking
      # lets the container reach it, while Xauthority keeps the proxy protected.
      network_args=(--network host)
      x11_args=(
        --env "DISPLAY=$DISPLAY"
        --env XAUTHORITY=/root/.Xauthority
        --env QT_X11_NO_MITSHM=1
        --env LIBGL_ALWAYS_SOFTWARE=1
        --mount "type=bind,src=$xauthority_path,dst=/root/.Xauthority,readonly"
      )
      shift
      ;;
    --session-role)
      session_role="${2:?missing session role}"
      [[ "$session_role" =~ ^[a-z0-9][a-z0-9-]*$ ]] || {
        echo "Invalid --session-role: $session_role" >&2
        exit 2
      }
      shift 2
      ;;
    --) shift; break ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

[[ $# -gt 0 ]] || { echo "Missing command after --" >&2; usage >&2; exit 2; }
[[ -d "$data_root" ]] || { echo "Missing data root: $data_root" >&2; exit 2; }
[[ -d "$calibration_root" ]] || { echo "Missing calibration root: $calibration_root" >&2; exit 2; }

mkdir -p "$lock_dir"
lock_fds=()
# Every process acquires resources in the same order, so multi-device tasks
# cannot deadlock each other while taking their lock set.
for resource in gemini white black wrist-2-4-1 wrist-2-4-3; do
  requested=false
  for requested_resource in "${requested_resources[@]:-}"; do
    if [[ "$requested_resource" == "$resource" ]]; then
      requested=true
      break
    fi
  done
  [[ "$requested" == true ]] || continue
  lock_path="$lock_dir/$resource.lock"
  exec {lock_fd}>"$lock_path"
  if ! flock --nonblock "$lock_fd"; then
    echo "Robot device is already in use: $resource (lock: $lock_path)." >&2
    exit 3
  fi
  lock_fds+=("$lock_fd")
done

container_cidfile="$(mktemp /tmp/forestbridge-container.XXXXXX.cid)"
rm -f "$container_cidfile"
container_token="${container_cidfile%.cid}"
container_token="${container_token##*.}"
container_name="forestbridge-session-$container_token"
session_pid="$$"
session_start="$(awk '{print $22}' "/proc/$session_pid/stat")"
watchdog_pid=""

# EXIT traps cannot run after SIGKILL. Keep a detached watchdog tied to this
# exact shell process so an abruptly lost SSH session cannot orphan Docker.
setsid bash -c '
  session_pid="$1"
  session_start="$2"
  cidfile="$3"
  container_name="$4"
  while [[ -r "/proc/$session_pid/stat" ]] &&
        [[ "$(awk '\''{print $22}'\'' "/proc/$session_pid/stat" 2>/dev/null)" == "$session_start" ]]; do
    sleep 1
  done
  # Docker may not have written the CID when the owner dies. The unique name
  # exists before launch, so wait briefly for an in-flight docker run.
  for attempt in {1..20}; do
    container_ref="$container_name"
    if ! docker inspect "$container_ref" >/dev/null 2>&1 && [[ -s "$cidfile" ]]; then
      container_ref="$(<"$cidfile")"
    fi
    if docker inspect "$container_ref" >/dev/null 2>&1; then
      docker stop --timeout 10 "$container_ref" >/dev/null 2>&1 ||
        docker kill "$container_ref" >/dev/null 2>&1 || true
      break
    fi
    sleep 1
  done
  rm -f "$cidfile"
' _ "$session_pid" "$session_start" "$container_cidfile" "$container_name" \
  </dev/null >/dev/null 2>&1 &
watchdog_pid=$!

docker_cmd=(docker run --rm \
  --name "$container_name" \
  --cidfile "$container_cidfile" \
  --label "forestbridge.session.role=$session_role" \
  "${interactive_args[@]}" \
  "${network_args[@]}" \
  "${x11_args[@]}" \
  --runtime nvidia \
  --ipc host \
  "${relay_env_args[@]}" \
  "${device_args[@]}" \
  --mount "type=bind,src=$repo_root,dst=/workspace" \
  --mount "type=bind,src=$data_root,dst=/data" \
  --mount "$calibration_mount" \
  --workdir /workspace \
  --env PYTHONPATH=/workspace/tools:/workspace/external/lerobot/src \
  "$image_name" \
  "$@")

cleanup_container() {
  local status=$?
  trap - EXIT HUP INT TERM
  if [[ -n "$watchdog_pid" ]]; then
    kill "$watchdog_pid" >/dev/null 2>&1 || true
  fi
  wait_attempts=1
  if [[ $status -ge 128 ]]; then
    wait_attempts=20
  fi
  for ((attempt = 1; attempt <= wait_attempts; attempt++)); do
    container_ref="$container_name"
    if ! docker inspect "$container_ref" >/dev/null 2>&1 && [[ -s "$container_cidfile" ]]; then
      container_ref="$(<"$container_cidfile")"
    fi
    if docker inspect "$container_ref" >/dev/null 2>&1; then
      echo "Stopping container $container_ref after host session exit." >&2
      docker stop --timeout 10 "$container_ref" >/dev/null 2>&1 || \
        docker kill "$container_ref" >/dev/null 2>&1 || true
      break
    fi
    if ((attempt < wait_attempts)); then
      sleep 1
    fi
  done
  rm -f "$container_cidfile"
  exit "$status"
}

trap cleanup_container EXIT
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM

set +e
"${docker_cmd[@]}"
status=$?
set -e
exit "$status"
