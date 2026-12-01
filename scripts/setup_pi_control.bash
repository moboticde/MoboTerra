# Source this in native control and diagnostic terminals on the Pi.
MOBOTERRA_PI_CONTROL_ROOT="$(cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")/.." && pwd)"
export MOBOTERRA_PI_CONTROL_ONLY=true
source "$MOBOTERRA_PI_CONTROL_ROOT/runtime/native-ros-env.sh" || return
source "$MOBOTERRA_PI_CONTROL_ROOT/config/raspberry-pi/pi-control.env" || return
unset MOBOTERRA_PI_CONTROL_ROOT
