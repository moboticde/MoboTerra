# MoboTerra 2 – command reference

Applies to the stable software baseline of 3 December 2026 ([a59d6d7](https://github.com/moboticde/MoboTerra/commit/a59d6d78e356a57f831a92619f5cab9812c4b1bc)).

Run these commands in a terminal on the Ubuntu robot PC. Installation commands run from the project directory; after installation, `moboterra-ctl` works from any directory while the project remains at its installed path. ROS 2 Jazzy, native ROMB and RViz are included in Docker. No separate ROS installation is required.

## Quick reference

| Task | Command |
| --- | --- |
| Start software | `sudo moboterra-ctl start` |
| Check robot status | `sudo moboterra-ctl status` |
| Stop software | `sudo moboterra-ctl stop` |
| Detailed status | `sudo moboterra-ctl status --verbose` |
| View recent ROS logs | `sudo moboterra-ctl logs --lines 200` |
| View startup errors | `sudo moboterra-ctl logs --host --lines 100` |
| Check CAN | `sudo moboterra-ctl can` |
| Validate configuration | `sudo moboterra-ctl check` |
| List ROS nodes | `sudo moboterra-ctl ros node list` |
| Open RViz from desktop | `moboterra-ctl rviz` |

Starting the software does not enable the drives. B2 requests drive initialization and enable; it is not a stop button. The supplied profile enables at measured steering angles with zero traction; subsequent neutral-return steering can move even while traction is zero. Use the independent hardware STOP for an immediate stop.

## Installation and updates

For a new PC, follow the complete [installation guide](docker-autostart.md). With the robot disconnected, install from the approved project:

```bash
cd ~/MoboTerra-main
bash ./install.sh --no-start
```

The installer prepares missing host dependencies, builds and checks the image, installs the CLI and registers the service. This option leaves the software stopped with boot startup disabled.

| Installer option | Result |
| --- | --- |
| No option | Build/check and install; enable startup at next boot, leave stopped now |
| `--no-start` | Install with boot startup disabled; leave stopped |
| `--start` | Enable boot startup and start ROS now |
| `--software-only` | Build/check image and install CLI without registering the robot service or loading CAN modules |
| `--image IMAGE` | Install a prepared complete image |
| `--image-archive FILE` | Load a local image archive; requires `--image` |
| `--ros-domain-id ID` | Set the ROS domain (0–232); omitted option preserves the project setting |
| `--owner USER` | Optional runtime-user override for service personnel |
| `--help` | List installer options |

Choose only one of `--start`, `--no-start` and `--software-only`. On an existing installation, `--software-only` preserves the deployed image selection and ROS domain.

When updating, secure the machine, stop the software, back up configuration and apply only the approved release. If using Git, first inspect the local checkout:

```bash
sudo moboterra-ctl stop
cd ~/MoboTerra-main
git status --short
git branch --show-current
git rev-parse HEAD
```

Do not pull over unreviewed local changes or select a newer release merely because it exists. Install the approved matching source and image as described in the [installation guide](docker-autostart.md). A source build with `--no-start` leaves boot startup disabled; re-enable it deliberately if required.

## Host service commands

| Command | Result |
| --- | --- |
| `sudo moboterra-ctl start` | Start ROS |
| `sudo moboterra-ctl stop` | Orderly shutdown and drive-disable verification |
| `sudo moboterra-ctl restart` | Stop and start deliberately |
| `sudo moboterra-ctl restart --if-running` | Restart only if the stack is already running |
| `sudo moboterra-ctl enable` | Enable startup at next boot without starting now |
| `sudo moboterra-ctl enable --now` | Enable boot startup and start now |
| `sudo moboterra-ctl disable` | Disable boot startup without stopping the running stack |
| `sudo moboterra-ctl disable --now` | Stop now and disable boot startup |
| `moboterra-ctl --help` | List supported CLI commands |

The service name is `moboterra-current-stack.service` and the container name is `moboterra-current-stack`. Run only one robot control stack.

The orderly shutdown allows 45 seconds for drive-disable verification. If disable cannot be verified, follow the independent machine stopping procedure. A software stop is not a substitute for emergency stop or STO.

## Understand robot status

```bash
sudo moboterra-ctl status
```

The current release displays the following information:

| Label | Meaning |
| --- | --- |
| Stack | Service state, automatic startup setting and container health |
| Image | Selected or running image identity (short form for SHA-256 IDs) |
| Vehicle | Effective mode, drive-enable state and motion permission |
| Reason | Additional explanation when motion is blocked, if available |
| Alerts | Reported reasons and affected components |
| Battery | Individual pack charge, voltage, supply state and health when available |
| Pack system | Aggregate battery readiness and stale/faulted packs |

Vehicle and battery details are available when the container is running and telemetry can be obtained. Unavailable data must not be interpreted as a healthy component or a stopped drive.

A healthy container does not establish robot readiness. The status command's exit code reports the service state, not permission to move.

For full systemd status, recent service messages and Docker image identity:

```bash
sudo moboterra-ctl status --verbose
```

The verbose view is a service/container diagnostic view, not a more detailed version of the vehicle and battery summary.

## Logs and CAN

| Command | Result |
| --- | --- |
| `sudo moboterra-ctl logs --lines 200` | Last 200 lines of ROS container output |
| `sudo moboterra-ctl logs --follow` | Follow live ROS output |
| `sudo moboterra-ctl logs --host --lines 100` | Last 100 lines of the host service journal |
| `sudo moboterra-ctl logs --host --follow` | Follow host service messages |
| `sudo moboterra-ctl can` | Inspect configured CAN links and statistics |

The default log history is 100 lines. Ctrl+C exits a live log display without stopping the robot.

Use host logs when the service fails before ROS starts. Use ROS logs for node and runtime faults.

For network inspection:

```bash
ip -br link
ip -br -4 addr
ip -details link show dev can0
```

The supplied configuration uses shared transmitting `can0` at 500 kbit/s for drives, radio and batteries. The CAN inspection command does not transmit messages. Do not apply the obsolete separate `can1` setup.

## Enter the current ROS environment

The container must be running. Prefix ROS 2 commands with `sudo moboterra-ctl ros` instead of `ros2`.

| Task | Command |
| --- | --- |
| List nodes | `sudo moboterra-ctl ros node list` |
| List topics and types | `sudo moboterra-ctl ros topic list -t` |
| List services and types | `sudo moboterra-ctl ros service list -t` |
| Inspect supervisor connections | `sudo moboterra-ctl ros node info /moboterra/mobotic_supervisor` |
| Inspect topic publishers/subscribers | `sudo moboterra-ctl ros topic info /moboterra/vehicle/mode` |
| Measure topic frequency | `sudo moboterra-ctl ros topic hz /moboterra/joint_states` |
| Inspect message definition | `sudo moboterra-ctl ros interface show mobotic_interfaces/msg/VehicleModeState` |
| List supervisor parameters | `sudo moboterra-ctl ros param list /moboterra/mobotic_supervisor` |
| Read configured body-speed limit | `sudo moboterra-ctl ros param get /moboterra/mobotic_supervisor max_velocity_linear` |

To open an interactive container shell with the correct ROS environment:

```bash
sudo moboterra-ctl shell
```

Inside the shell, use ordinary ROS commands, for example:

```bash
printenv ROS_DOMAIN_ID
ros2 node list
exit
```

The stable source uses domain 43, but the installed value may be different. External tools must use the installed domain. Plain `docker exec ... bash` does not source the project ROS environment.

## Read robot feedback

Use these read-only commands to inspect the most useful topics:

| Information | Command |
| --- | --- |
| Vehicle mode and readiness | `sudo moboterra-ctl ros topic echo --once /moboterra/vehicle/mode` |
| Radio controls | `sudo moboterra-ctl ros topic echo --once /moboterra/operator/state` |
| Drive feedback | `sudo moboterra-ctl ros topic echo --once /moboterra/wheel_modules/status` |
| Joint measurements | `sudo moboterra-ctl ros topic echo --once /moboterra/joint_states` |
| Measured body velocity | `sudo moboterra-ctl ros topic echo --once /moboterra/vehicle/measured_velocity` |
| Odometry | `sudo moboterra-ctl ros topic echo --once /moboterra/vehicle/odom` |
| Overall battery readiness | `sudo moboterra-ctl ros topic echo --once /moboterra/battery/system_state` |
| Battery 1 | `sudo moboterra-ctl ros topic echo --once /moboterra/battery/battery1/state` |
| Battery 2 | `sudo moboterra-ctl ros topic echo --once /moboterra/battery/battery2/state` |
| Front scanner field | `sudo moboterra-ctl ros topic echo --once /moboterra/scanner/front_left/safety_zone_status` |
| Rear scanner field | `sudo moboterra-ctl ros topic echo --once /moboterra/scanner/rear_right/safety_zone_status` |
| Diagnostics | `sudo moboterra-ctl ros topic echo --once /moboterra/diagnostics` |

Remove `--once` to monitor continuously. Topic commands may wait for a publisher. Ctrl+C exits the monitor without stopping the robot.

Battery `percent` and `minimum_percent` fields use whole percentages; -1 means unavailable. The older fractional fields `percentage` and `minimum_percentage` use 0–1. See [the operating manual](customer_manual.md#7-ros-monitoring-and-visualization).

## RViz visualization

From a logged-in graphical desktop on the robot PC with X11 or XWayland:

```bash
moboterra-ctl rviz
```

RViz uses the installed image and project display settings, namespace, ROS domain and TF remappings. It may request Docker sudo access. No native ROS or `xhost` change is needed.

Closing RViz does not stop the robot. Do not start a second robot state publisher or native hardware stack alongside the Docker stack.

## Drive enable and fault recovery

The following service calls change the robot state. They are for authorized operators or integrators under controlled conditions, not diagnostic commands. Keep the area and steering sweep clear, secure the machine as appropriate, and correct reported blockers first.

Normal enable uses a fresh B2 press with neutral controls. The equivalent supervised enable request is:

```bash
sudo moboterra-ctl ros service call /moboterra/wheel_modules/enable_drives \
  std_srvs/srv/Trigger '{}'
```

The separate supervised fault-clear transaction is:

```bash
sudo moboterra-ctl ros service call /moboterra/wheel_modules/clear_errors \
  std_srvs/srv/Trigger '{}'
```

An accepted request is not a completed operation. Monitor `vehicle/mode` for reset progress, reason codes, readiness and drive state. The configured recovery deadline is 20 seconds; the drive startup attempt is bounded to 15 seconds. Do not infer standstill from missing feedback.

See [drive startup and recovery](drive_startup.md) for admission conditions and recovery behavior.

## Select an operating mode

Only use these requests when the robot is in a controlled operating area and the application command source is understood. Existing external publishers can cause motion once the requested source is permitted.

| Value | Mode | Command source |
| --- | --- | --- |
| 0 | MANUAL | Radio control |
| 1 | AUTONOMOUS | Body velocity candidates |
| 2 | KINEMATICOFF | Steering position and traction current candidates |

Modes 3 (SAFETY), 4 (ERROR) and 255 (UNKNOWN) are automatic states and cannot be selected.

Example: request MANUAL.

```bash
sudo moboterra-ctl ros service call /moboterra/vehicle/set_mode \
  mobotic_interfaces/srv/SetVehicleMode '{requested_mode: 0}'
```

Replace the value only with the intended selectable mode. Check the effective mode, transition progress and motion permission on `vehicle/mode`. A mode request neither enables drives nor establishes that a transition has completed. See [the interface reference](ros_interface_manual.md#modes-and-transition-behavior) for the full contract.

## Select autonomy steering

The steering selection is separate from the vehicle operating mode.

| Value | Steering | Accepted command |
| --- | --- | --- |
| 0 | STANDARD | Forward, sideways and yaw |
| 1 | CRAB | Translation only; yaw must be zero |
| 2 | ACKERMANN | Forward/reverse and bounded yaw; no sideways motion or rotation in place |

Choose the intended selection. The following are alternatives, not a sequence to execute:

```bash
# STANDARD
sudo moboterra-ctl ros service call /moboterra/set_steering \
  mobotic_interfaces/srv/SetSteeringMode '{mode: 0}'

# CRAB
sudo moboterra-ctl ros service call /moboterra/set_steering \
  mobotic_interfaces/srv/SetSteeringMode '{mode: 1}'

# ACKERMANN
sudo moboterra-ctl ros service call /moboterra/set_steering \
  mobotic_interfaces/srv/SetSteeringMode '{mode: 2}'
```

Monitor status:

```bash
sudo moboterra-ctl ros topic echo /moboterra/vehicle/mode
```

Wait until `steering_transition_in_progress` is false and `steering_mode` matches the request. The transition requires fresh measured standstill for 0.25 seconds, with a 10-second deadline. Fresh compatible commands are needed afterward. MANUAL permits stationary preselection; KINEMATICOFF rejects selection. A steering request does not enable drives or select AUTONOMOUS.

For restrictions and incompatible-command handling, see [autonomy steering selection](ros_interface_manual.md#autonomy-steering-selection).

## Reset local odometry

This service resets wheel-derived local odometry only after measured standstill checks. Coordinate the reset with any external localization application.

```bash
sudo moboterra-ctl ros service call /moboterra/vehicle/reset_odometry \
  std_srvs/srv/Trigger '{}'
```

Do not use it as a physical stop or absolute localization command.

## Configuration check and rollback

Validate the persistent configuration without starting the robot:

```bash
sudo moboterra-ctl check
```

This checks configuration and selected dependencies in an isolated container without physical networking or CAN. It does not establish correct physical behavior.

For YAML changes, follow [robot configuration](robot_configuration.md): stop, back up, edit, validate and deliberately restart. Code and interface changes require rebuilding the affected software.

If an approved software update needs to be reversed, secure the robot and use:

```bash
sudo moboterra-ctl rollback
```

Rollback selects the previous installed image after stopping ROS and validating that image against the current configuration. If validation fails, the selected image remains unchanged. It retains current configuration and leaves the stack stopped. It does not restore source, calibration, firmware or YAML backups. The option `--start` additionally starts ROS after rollback; use only for an explicitly authorized startup.

## Native maintenance and RViz

The normal customer installation uses Docker. Native launchers are engineering tools that require their own ROS overlays and runtime; never run them alongside the Docker hardware stack.

See [native engineering settings](pi-settings.md) for those tools, or [RViz visualization](#rviz-visualization) for the standard customer viewer.

## Further information

- [Troubleshooting](troubleshooting.md)
- [Operating manual](customer_manual.md)
- [Installation on a new PC](docker-autostart.md)
- [Software architecture](software_architecture.md)
- [Robot configuration](robot_configuration.md)
- [ROS interface reference](ros_interface_manual.md)
- [Documentation index](README.md)
