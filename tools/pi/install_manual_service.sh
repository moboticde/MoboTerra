#!/usr/bin/env bash
set -euo pipefail
if [[ "$EUID" -ne 0 ]]; then
  echo 'Run with sudo: sudo bash install-service.sh /absolute/path/to/manual-runtime [USB_SERIAL]' >&2
  exit 1
fi
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
runtime="$(readlink -f -- "${1:?Supply the extracted native manual runtime directory}")"
serial="${2:-}"
owner="${SUDO_USER:-}"
if [[ -z "$owner" || "$owner" == root ]]; then
  echo 'Use sudo from the normal robot user account.' >&2
  exit 1
fi
robot_home="$(getent passwd "$owner" | cut -d: -f6)"
[[ -n "$robot_home" && -r /opt/ros/jazzy/setup.bash ]] || exit 1
[[ -r "$runtime/runtime/native-ros-env.sh" && -f "$runtime/scripts/start_manual_transport" ]] || {
  echo 'Install the native manual ARM64 release before enabling this service.' >&2; exit 1;
}
[[ "$(cat "$runtime/BUILD_COMMIT")" == 4f57a8ec0f44e03e29bb1ba25805b27d4f635b98 ]] || {
  echo 'This service update is tested against manual release 4f57a8e.' >&2; exit 1;
}
# Reconfiguration is allowed only after existing managed processes have stopped.
systemctl stop moboterra-manual.service 2>/dev/null || true
for unit in moboterra-current-stack.service moboterra-supervisor.service moboterra-joystick-listener.service; do
  if [[ "$(systemctl show "$unit" --property=LoadState --value)" != not-found ]]; then
    systemctl disable --now "$unit"
  fi
done
PYTHONDONTWRITEBYTECODE=1 python3 - "$root" <<'PY'
import sys
sys.path.insert(0, sys.argv[1])
from manual_service import stack_processes
active = stack_processes()
if active:
    for pid, command in active:
        print(f'Existing native stack: PID {pid}: {command}', file=sys.stderr)
    raise SystemExit('Stop the previous native stack with Ctrl+C in its original terminal, then rerun this installer.')
PY
destination=/usr/local/lib/moboterra-manual-service
install -d -m 755 "$destination"
install -m 644 "$root/manual_service.py" "$root/can_link.py" "$destination/"
stage="$(mktemp -d)"
trap 'rm -f -- "$stage/moboterra-manual.service"; rmdir -- "$stage"' EXIT
python3 "$destination/manual_service.py" --runtime "$runtime" unit \
  --user "$owner" --home "$robot_home" --serial "$serial" > "$stage/moboterra-manual.service"
systemd-analyze verify "$stage/moboterra-manual.service"
install -m 644 "$stage/moboterra-manual.service" /etc/systemd/system/moboterra-manual.service
systemctl daemon-reload
systemctl enable moboterra-manual.service
# Do not block the SSH installer while waiting for an unplugged/powered-off bus.
systemctl start --no-block moboterra-manual.service
echo 'Enabled moboterra-manual.service for boot and CAN reconnect recovery.'
echo 'Motion requires fresh neutral controls, RP2 and a new B2 enable after every recovery.'
echo 'Status: sudo systemctl status moboterra-manual.service --no-pager'
echo 'Logs:   sudo journalctl -u moboterra-manual.service -f'
