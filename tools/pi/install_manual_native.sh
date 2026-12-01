#!/usr/bin/env bash
# Included at the root of the prebuilt native ARM64 release archive.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
[[ "$(uname -m)" == aarch64 ]] || { echo 'This package requires ARM64 Linux.' >&2; exit 1; }
[[ -r /opt/ros/jazzy/setup.bash ]] || { echo 'Install the host ROS 2 Jazzy runtime first.' >&2; exit 1; }
[[ -f "$root/overlay/local_setup.bash" && -f "$root/BUILD_COMMIT" ]] || exit 1
if pgrep -f '^/[^ ]*/mobotic_driver --ros-args' >/dev/null; then
  echo 'Stop the previous MoboTerra stack before installing this runtime.' >&2
  exit 1
fi
profile="${1:-}"
if [[ -n "$profile" ]]; then
  [[ -f "$profile" ]] || { echo "Missing platform profile: $profile" >&2; exit 1; }
  destination="$root/overlay/share/mobotic_config/config/platform.yaml"
  if [[ ! "$profile" -ef "$destination" ]]; then
    cp -- "$destination" "$destination.release-original"
    cp -- "$profile" "$destination"
  fi
fi
mkdir -p "$root/runtime"
cat > "$root/runtime/native-ros-env.sh" <<'ENV'
# Source from a diagnostic terminal; hardware nodes are not started here.
moboterra_manual_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
export MOBOTERRA_ROS_OVERLAY="$moboterra_manual_root/overlay"
export MOBOTERRA_ROMB_RUNTIME="$moboterra_manual_root/romb"
export MOBOTERRA_RUNTIME_PROFILE=light MOBOTERRA_PI_CONTROL_ONLY=true
source "$moboterra_manual_root/scripts/setup_ros.bash" || return
unset moboterra_manual_root
ENV
set +u
source "$root/runtime/native-ros-env.sh"
set -u
ros2 run mobotic_config check_config
python3 - <<'PY'
import os
from pathlib import Path
import subprocess
import rclpy
import mobotic_bringup.manual_drive_control
import mobotic_manual_control.remdevice
from mobotic_kinematics.romb.runtime import runtime_command
command, env = runtime_command([])  # checks architecture and vendor hash
targets = [(Path(command[0]), env)]
targets += [(Path(os.environ['MOBOTERRA_ROS_OVERLAY']) / 'lib/mobotic_driver' / name, os.environ)
            for name in ('mobotic_driver', 'paced_socket_can_sender')]
for path, environment in targets:
    result = subprocess.run(['ldd', str(path)], env=environment, capture_output=True, text=True)
    if result.returncode or 'not found' in result.stdout:
        raise SystemExit(f'Missing runtime libraries for {path}:\n{result.stdout}{result.stderr}')
print('Native ARM64 manual runtime verified. No local build performed.')
PY
echo 'Installed separately; previous runtime retained. No service or hardware stack started.'
printf 'Start: bash "%s/scripts/start_manual_transport"\n' "$root"
printf 'Virtual-only check: source "%s/runtime/native-ros-env.sh"; python3 "%s/checks/manual_transport_smoke.py"\n' "$root" "$root"
