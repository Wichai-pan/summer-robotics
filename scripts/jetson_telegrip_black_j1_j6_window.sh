#!/usr/bin/env bash
set -euo pipefail

service_url="${TELEGRIP_URL:-https://127.0.0.1:8443}"
duration_s="${TELEGRIP_TEST_DURATION_S:-30}"
countdown_s="${TELEGRIP_COUNTDOWN_S:-5}"
engage_requested=false

[[ "$duration_s" =~ ^[0-9]+$ ]] && ((duration_s >= 1 && duration_s <= 60)) || {
  echo "TELEGRIP_TEST_DURATION_S must be an integer from 1 to 60." >&2
  exit 2
}
[[ "$countdown_s" =~ ^[0-9]+$ ]] && ((countdown_s >= 5)) || {
  echo "TELEGRIP_COUNTDOWN_S must be an integer of at least 5." >&2
  exit 2
}

robot_action() {
  local response
  response="$(
    curl --silent --insecure \
      --header 'Content-Type: application/json' \
      --data "{\"action\":\"$1\"}" \
      "$service_url/api/robot" 2>/dev/null || true
  )"
  python3 -c 'import json,sys; data=json.load(sys.stdin); ok=data.get("success") is True; print(data.get("error", "TeleGrip rejected the action"), file=sys.stderr) if not ok else None; raise SystemExit(0 if ok else 1)' <<<"$response"
}

status_field() {
  local response
  response="$(curl --silent --insecure "$service_url/api/status" 2>/dev/null || true)"
  python3 -c 'import json,sys; print(json.load(sys.stdin).get(sys.argv[1]))' "$1" \
    <<<"$response"
}

emergency_disengage() {
  if [[ "$engage_requested" == true ]]; then
    robot_action emergency_disconnect >/dev/null 2>&1 || true
    echo "Emergency disconnect requested; verify black-arm torque registers are zero."
  fi
}
trap emergency_disengage EXIT HUP INT TERM

[[ "$(status_field robot_connected)" == "True" ]] || {
  echo "TeleGrip robot interface is not connected; refusing test." >&2
  exit 2
}
[[ "$(status_field robotEngaged)" == "False" ]] || {
  echo "Robot is already engaged; refusing test." >&2
  exit 2
}
[[ "$(status_field vrConnected)" == "True" ]] || {
  echo "Quest WebSocket is not connected; enter XR before starting countdown." >&2
  exit 2
}
[[ "$(status_field vrStreamFresh)" == "True" ]] || {
  echo "Quest is connected but controller frames are stale; make both controllers visible." >&2
  exit 2
}

echo "BLACK ARM ONLY: J1-J6; the entire white arm remains locked."
echo "Range: J1-J5 use full model limits; J6 uses physical 0-45 deg endpoints."
echo "Speed guards: J1-J5 <=1 deg/s; J6 <=20 deg/s."
echo "Startup: stale goals are acquired one joint at a time, then the black arm"
echo "moves to the recorded Relax pose at <=1 deg/s (J6 <=20 deg/s). Do not"
echo "operate VR until the terminal reports vr_ready. Unexpected motion stops torque."
echo "Window: ${duration_s}s. VR loss, >12 deg tracking error, serial error,"
echo "or unexpected motion must immediately disengage; keep 12V cutoff ready."
echo "Operator sequence after engage: release left Grip once, then press it;"
echo "move about 10 mm forward/back, right/left, and up/down, returning to origin;"
echo "then pitch about 3 deg; test J5 about 3 deg in each direction around Relax"
echo "and return to origin; stop if cable tension or direction is unexpected."
echo "J6: press Trigger then release once to open; press/hold again to close;"
echo "release reopens. Stop immediately if direction or motion is unexpected."
read -r -p "Type ARM_BLACK_J1_J6 in this Jetson terminal to arm countdown: " answer
[[ "$answer" == "ARM_BLACK_J1_J6" ]] || {
  echo "Cancelled; no engage request sent."
  exit 0
}

for ((remaining=countdown_s; remaining>=1; remaining--)); do
  [[ "$(status_field vrConnected)" == "True" ]] || {
    echo "Quest disconnected during countdown; refusing Engage." >&2
    exit 2
  }
  [[ "$(status_field vrStreamFresh)" == "True" ]] || {
    echo "Quest controller frames went stale during countdown; refusing Engage." >&2
    exit 2
  }
  echo "Engaging BLACK J1-J6 in $remaining..."
  sleep 1
done

engage_requested=true
robot_action connect >/dev/null
for ((elapsed=0; elapsed<245; elapsed++)); do
  phase="$(status_field control_phase)"
  [[ "$phase" == "vr_ready" ]] && break
  [[ "$phase" != "emergency_stopped" ]] || {
    echo "Startup stopped by a safety fault." >&2
    exit 3
  }
  if ((elapsed >= 5)) && [[ "$phase" == "torque_off" ]]; then
    echo "Startup request was rejected before acquisition." >&2
    exit 3
  fi
  sleep 1
done
[[ "$(status_field control_phase)" == "vr_ready" ]] || {
  echo "Relax startup did not reach vr_ready before timeout." >&2
  exit 3
}

echo "RELAX REACHED; vr_ready for at most ${duration_s}s."
for ((elapsed=0; elapsed<duration_s; elapsed++)); do
  sleep 1
  [[ "$(status_field control_phase)" == "vr_ready" ]] || {
    echo "TeleGrip disengaged early at ${elapsed}s; stop moving controllers."
    exit 4
  }
done

echo "Window complete; requesting normal return to Relax."
robot_action disconnect >/dev/null
for ((elapsed=0; elapsed<245; elapsed++)); do
  phase="$(status_field control_phase)"
  if [[ "$phase" == "torque_off" && "$(status_field robotEngaged)" == "False" ]]; then
    engage_requested=false
    echo "RELAX RETURN COMPLETE; torque-off reported."
    exit 0
  fi
  [[ "$phase" != "emergency_stopped" ]] || {
    echo "Return stopped by a safety fault; verify torque is off." >&2
    exit 5
  }
  sleep 1
done
echo "Relax return timed out; requesting emergency torque-off." >&2
exit 6
