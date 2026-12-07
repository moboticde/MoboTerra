# MoboTerra 2 – troubleshooting

Applies to the stable software baseline of 3 December 2026 ([a59d6d7](https://github.com/moboticde/MoboTerra/commit/a59d6d78e356a57f831a92619f5cab9812c4b1bc)).

Use this guide to identify common problems without changing the robot configuration or source code. Run commands on the Ubuntu robot PC.

If the robot behaves unexpectedly, use the approved independent machine stopping procedure. Secure the robot before inspecting connections or performing recovery. Do not bypass safety functions, increase limits or repeatedly reset an unresolved fault.

## 1. Start with the robot status

```bash
sudo moboterra-ctl status
```

| What you see | Where to look next |
| --- | --- |
| Service inactive or failed | [Software does not start](#2-software-does-not-start) |
| Container running, motion blocked | [Robot does not move](#3-robot-does-not-move) |
| B2 enable required | [Drives cannot be enabled](#4-drives-cannot-be-enabled) |
| Operator unavailable | [Radio control](#5-radio-control-does-not-work) |
| Missing drive feedback | [CAN and drive communication](#6-can-or-drive-communication-fails) |
| Battery not ready | [Battery problems](#7-battery-not-ready-or-telemetry-missing) |
| Scanner warning or stop | [Scanner problems](#8-scanner-warning-or-protective-stop) |
| Missing ROS topics | [ROS communication](#9-ros-topics-or-services-are-unavailable) |
| Missing visualization or pose | [RViz and odometry](#10-rviz-or-odometry-does-not-work) |

Read the Vehicle, Reason, Alerts, Battery and Pack system lines together. A healthy Docker container does not establish motion readiness. Missing telemetry is not proof of standstill.

## 2. Software does not start

Check the service and host journal first:

```bash
sudo moboterra-ctl status --verbose
sudo moboterra-ctl logs --host --lines 100
```

| Symptom | First check |
| --- | --- |
| Control command missing | Was the approved project successfully installed? |
| Docker or image error | Installed image, Docker service and installer output |
| No robot address on a connected wired Ethernet interface | Ethernet cable, active physical port and assigned IPv4 address |
| Several eligible wired addresses | Select the correct robot-facing address as described in the installation guide |
| CAN interface missing or incorrect | Physical CAN adapter, Linux driver and configured link |
| Duplicate stack detected | Stop the other launch using its proper shutdown procedure |
| Configuration error | Restore or correct the approved YAML, then run the isolated check |

Useful read-only checks:

```bash
systemctl status docker --no-pager
ip -br link
ip -br -4 addr
ip -details link show dev can0
sudo moboterra-ctl check
```

The current deployment needs connected wired Ethernet and the configured shared CAN interface. The network/CAN preflight has a shared 60-second timeout. The configuration check can run without physical CAN or networking; it does not verify physical connections.

If an installation is intentionally stopped or disabled at boot, that is not itself a fault. After correcting the cause and securing the robot, use `sudo moboterra-ctl start` only when authorized to start the hardware stack.

See [installation on a new PC](docker-autostart.md) for network settings and installation options.

## 3. Robot does not move

If the container is running, inspect the supervisor:

```bash
sudo moboterra-ctl ros topic echo --once /moboterra/vehicle/mode
```

| Field | What to check |
| --- | --- |
| `current_mode` | Effective mode; ERROR and SAFETY indicate automatic inhibition |
| `selected_mode` | Intended command source |
| `readiness_known` | Whether readiness has been established |
| `ready_to_drive` | Whether required readiness conditions are met |
| `drives_enabled` | Reported enable state |
| `motion_permitted` | Current permission from the supervisor |
| `transition_in_progress` | A source or steering transition is still running |
| `reason_codes`, `status_message` | Specific reason and recovery instruction |

If motion is blocked, investigate the reported reason. If motion is permitted but the robot does not respond, check that the intended source is selected and providing valid fresh commands. In MANUAL, inspect the radio input. In AUTONOMOUS or KINEMATICOFF, inspect the application candidate topic and its timestamps.

Do not publish directly to the internal driver command topics to test motion. See [ROS interface reference](ros_interface_manual.md).

## 4. Drives cannot be enabled

At startup and after blocking faults, the supervisor normally waits for a new B2 request. Restoring a connection or clearing a fault does not automatically re-enable the drives.

Read the current operator instruction:

```bash
sudo moboterra-ctl ros topic echo --once /moboterra/vehicle/mode --field status_message
```

Typical recovery blockers include invalid or missing operator input, non-neutral controls, disconnected HV, missing battery telemetry, charging, scanner problems and drive faults.

After correcting the specific cause, and only when authorized to resume operation:

1. Verify the operating area and steering sweep are clear.
2. Keep the controls neutral and verify the applicable readiness conditions.
3. Release B2 and press it once.
4. Wait for the supervisor to report the recovery result and valid readiness.
5. If recovery fails, diagnose its new reported cause before another attempt.

B2 does not toggle the drives off. Holding it does not retry recovery. The supplied profile initializes with zero traction; steering may move under the neutral-home behavior after readiness is established. Keep clear of the wheels even when the robot is not travelling.

| Recovery indication | Meaning |
| --- | --- |
| `reset_in_progress` | Recovery has not completed |
| `RESET_ADMISSION_TIMEOUT` | Driver admission was not confirmed in time |
| `RESET_TIMEOUT` | Overall recovery deadline was exceeded |
| `DRIVE_STARTUP_FAILED:<module>` | Drive startup failed for the named module |

The default recovery deadline is 20 seconds; the drive startup attempt is bounded to 15 seconds. The driver admission timeout is 2 seconds by default. See [drive startup and B2 recovery](drive_startup.md) for the detailed sequence.

## 5. Radio control does not work

```bash
sudo moboterra-ctl ros topic echo --once /moboterra/operator/state
sudo moboterra-ctl ros topic echo --once /moboterra/vehicle/mode
sudo moboterra-ctl logs --lines 200
```

Check whether the radio is connected, controls are valid and neutral, and the reported STOP state is known. Confirm the selected vehicle mode. Normal manual operation uses MANUAL and RP2 Safety Enabled.

Check the transmitter power, receiver power and CAN connection. Read any receiver fault or EMCY information in the operator status and logs. A receiver error-register warning can be advisory in the current profile; fresh valid input and STOP/link checks are still required.

`OPERATOR_LOST` indicates loss of required operator readiness. Restore valid input and follow the supervised B2 recovery procedure when authorized. Do not treat another B2 press as a receiver reset.

For persistent receiver faults or the approved radio-triggered software restart, consult the [PAIL radio guide](../src/mobotic_manual_control/README.md). A software restart is not a substitute for diagnosing lost input or a physical stopping function.

## 6. CAN or drive communication fails

Inspect the current CAN link:

```bash
sudo moboterra-ctl can
sudo moboterra-ctl ros topic echo --once /moboterra/wheel_modules/status
sudo moboterra-ctl logs --lines 200
```

The supplied hardware profile uses one transmitting `can0` link at 500000 bit/s. It carries drive, radio and battery communication. The host service configures it at startup.

| CAN indication | First check |
| --- | --- |
| Interface missing | Adapter and Linux driver |
| Incorrect bitrate or listen-only setting | Approved hardware and host configuration |
| BUS-OFF, rising errors or repeated timeouts | Wiring, termination, device power and bus condition; refer to service personnel |
| One module missing feedback | Power and CAN connection for that module; report its name and fault details |
| All modules and other CAN devices unavailable | Shared CAN connection and adapter |

Do not send manual CAN frames, force link resets or change CAN wiring while the robot is operating.

The wheel status message contains separate steering and traction drive records. Inspect native faults, startup flags, enabled state, feedback freshness and position validity. A zero fault code without fresh feedback does not prove a healthy drive.

For hardware assignments and units, see [four-module setup](four_module_setup.md) and [controller object mapping](controller_object_mapping.md).

## 7. Battery not ready or telemetry missing

The standard status summary displays both configured packs. To inspect the underlying data:

```bash
sudo moboterra-ctl ros topic echo --once /moboterra/battery/system_state
sudo moboterra-ctl ros topic echo --once /moboterra/battery/battery1/state
sudo moboterra-ctl ros topic echo --once /moboterra/battery/battery2/state
```

| Condition | First check |
| --- | --- |
| One pack has no telemetry | Pack power, shared CAN connection and approved participant mapping |
| Both packs have no telemetry | Shared CAN link, battery power and monitor logs |
| `high_voltage_connected: false` | Approved battery/HV operating procedure; do not open electrical enclosures |
| Charging condition reported | Charger status and approved disconnection procedure |
| `stale_batteries` or `faulted_batteries` | Identify the reported pack and investigate the cause |
| Charge below 20% | Low-charge warning; arrange charging according to the operating procedure |

The supervisor uses the aggregate `battery/system_state`, not only the primary pack. Low charge below 20% is advisory in this profile. Missing or invalid telemetry, HV loss, applicable faults and charging conditions can block readiness.

A whole `percent` or `minimum_percent` of -1 means unavailable; NaN in a floating measurement means invalid or unavailable. Neither means zero charge. The battery monitor is receive-only and does not provide contactor or charger control.

## 8. Scanner warning or protective stop

Inspect both scanner field-status topics:

```bash
sudo moboterra-ctl ros topic echo --once /moboterra/scanner/front_left/safety_zone_status
sudo moboterra-ctl ros topic echo --once /moboterra/scanner/rear_right/safety_zone_status
```

| Condition | Meaning / first check |
| --- | --- |
| Warning field active | The applicable software speed cap is at most 0.3 m/s |
| Protective field active | Motion is inhibited; investigate obstacles from a safe position |
| Scanner monitor lost | Check scanner power, Ethernet cable and selected network |
| Invalid or stale field status | Check scanner communication and diagnostic logs |
| RP2 status unavailable or incorrect | Verify the radio selector and its reported state |

Keep RP2 at Safety Enabled for normal operation. Both autonomous modes require a fresh valid Safety Enabled selector. Do not use the restricted manual bypass as a troubleshooting remedy.

The front-left scanner normally uses .5 and the rear-right scanner .6 on the selected robot subnet. See [Ethernet configuration](docker-autostart.md#4-configure-the-robot-ethernet-connection).

LaserScan data alone is not proof of valid protective fields. The independent physical stop and STO system must remain effective.

## 9. ROS topics or services are unavailable

First check from the robot PC, inside the installed environment:

```bash
sudo moboterra-ctl status
sudo moboterra-ctl ros node list
sudo moboterra-ctl ros topic list -t
sudo moboterra-ctl ros service list -t
```

If the local topics are present but not visible from an external computer, check:

- Matching installed ROS domain (43 in the supplied source, but configurable).
- Correct namespace (`/moboterra` in the supplied profile).
- Network reachability, DDS discovery, compatible QoS and network permissions.
- Matching custom ROS message definitions and sourced workspace.

Read the actual domain:

```bash
sudo moboterra-ctl shell
printenv ROS_DOMAIN_ID
exit
```

If an application discovers topics but its motion candidates are rejected, verify fresh source timestamps, synchronized clocks, mode and steering policy, correct message type and body frame. The body-velocity candidate must use `base_link`; the current command freshness limit is 0.25 seconds.

See [ROS interface reference](ros_interface_manual.md) for exact requirements. Do not start another hardware stack to fix ROS discovery.

## 10. RViz or odometry does not work

Start RViz from the logged-in graphical desktop:

```bash
moboterra-ctl rviz
```

If it does not open, check the desktop session, X11/XWayland, display credentials and Docker access. Do not disable display access controls as a workaround.

If the robot model is missing or static, inspect:

```bash
sudo moboterra-ctl ros node list
sudo moboterra-ctl ros topic echo --once /moboterra/joint_states
sudo moboterra-ctl ros topic echo --once /moboterra/vehicle/measured_velocity
sudo moboterra-ctl ros topic echo --once /moboterra/vehicle/odom
```

Use the supplied RViz configuration and its namespaced TF topics. The fixed frame is `odom`. Check the robot state publisher and odometry node, and the availability of fresh wheel feedback. Do not start a duplicate robot state publisher.

Odometry is calculated from measured wheel motion and can drift. It is not absolute localization. Missing odometry or zero reported velocity alone is not proof of physical standstill.

## 11. Common supervisor reason codes

The following codes are present in the stable implementation. A suffix after a colon can identify the affected module or scanner.

| Reason code | Interpretation |
| --- | --- |
| `B2_ENABLE_REQUIRED` | A fresh supervised enable request is required after readiness checks |
| `OPERATOR_LOST` | Required operator readiness lost |
| `OPERATOR_ESTOP_UNKNOWN` | Operator emergency-stop state is unknown |
| `BMS_MONITOR_LOST` | Battery monitor data unavailable or stale |
| `BMS_FAULT` | Battery readiness/fault condition; read aggregate status detail |
| `LOW_BATTERY_SOC` | Advisory low charge |
| `SCANNER_MONITOR_LOST:<scanner>` | Required scanner field monitoring lost |
| `SCANNER_WARNING:<scanner>` | Scanner warning field active |
| `SAFETY_DISABLED_RP2` | RP2 software safety selection disabled |
| `DRIVER_STATUS_INVALID` | Driver status incomplete or invalid |
| `DRIVE_FAULT:<module>` | Drive fault reported |
| `DRIVE_FEEDBACK_LOST:<module>` | Required drive feedback lost |
| `POSITION_CONTINUITY_UNKNOWN:<module>` | Steering position continuity not established |
| `DRIVE_STARTUP_FAILED:<module>` | Drive initialization failed |
| `RESET_ADMISSION_TIMEOUT` | Recovery admission timed out |
| `RESET_TIMEOUT` | Recovery deadline exceeded |
| `MODE_TRANSITION_TIMEOUT` | Source or steering transition timed out |
| `AUTONOMY_STEERING_COMMAND_REJECTED` | Incompatible autonomy steering command |

This is a quick reference, not an exhaustive code list. Always read `status_message` and the component diagnostics. Do not change a safety or readiness setting to suppress an error.

## 12. Information to send to Mobotic support

If the issue persists, keep the robot secured and collect the following information without clearing the fault history:

- Robot identity, date and time of the issue, software revision and image identity.
- What the operator or application was doing when the issue appeared.
- Exact status message, reason codes and affected module or sensor.
- Recent host and ROS logs, CAN status and relevant feedback.
- Recent configuration or hardware changes.

Useful commands:

```bash
sudo moboterra-ctl status
sudo moboterra-ctl status --verbose
sudo moboterra-ctl logs --host --lines 200
sudo moboterra-ctl logs --lines 200
sudo moboterra-ctl can
```

If ROS is running:

```bash
sudo moboterra-ctl ros topic echo --once /moboterra/vehicle/mode
sudo moboterra-ctl ros topic echo --once /moboterra/diagnostics
```

Send the relevant outputs through the approved support channel. Topic commands can wait for data; Ctrl+C exits the monitor without stopping the software. Review logs for confidential network or application information before sharing.

## Further information

- [Operating manual](customer_manual.md)
- [Command reference](commands.md)
- [Installation guide](docker-autostart.md)
- [Robot configuration](robot_configuration.md)
- [ROS interface reference](ros_interface_manual.md)
- [Drive startup and B2 recovery](drive_startup.md)
- [Documentation index](README.md)
