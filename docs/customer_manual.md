# MoboTerra 2 operating manual

Software baseline: [3 December 2026 – a59d6d7](https://github.com/moboticde/MoboTerra/commit/a59d6d78e356a57f831a92619f5cab9812c4b1bc).

This manual is for operators, service technicians and application integrators. Start with sections 1–5 for normal operation. Sections 6–9 cover maintenance, ROS integration and handover.

## 1. About MoboTerra

MoboTerra is a vehicle control platform with four powered wheel modules. Each module has a steering drive and a traction drive. The software supports radio control and commands from an external autonomy application. It does not include autonomous navigation or route planning.

| Item | Supplied configuration |
| --- | --- |
| Wheel modules | Four, with eight miControl drives |
| Operating system | Ubuntu 24.04, with ROS 2 Jazzy inside Docker |
| Kinematics | Native ROMB solver |
| CAN | Shared `can0`, 500 kbit/s |
| Scanners | Front left and rear right, via Ethernet |
| Batteries | Two monitored packs |
| ROS namespace / domain | `/moboterra` / 42 |
| Configured maximum linear speed | 2.0 m/s |

The software is not a safety-rated controller. The independent emergency stop, brakes and STO circuit must remain effective. Configured limits are not measured or certified machine performance.

## 2. Installation on a new PC

A qualified technician must prepare an Ubuntu 24.04 AMD64 or ARM64 computer with administrator access, wired Ethernet and a compatible SocketCAN interface. Internet access is needed for missing host packages.

Copy the approved project release to a permanent local folder, for example `~/MoboTerra-main`. Keep the project there after installation. Do not copy generated `runtime/` files from another PC.

For a new installation from source, keep the robot disconnected and run:

```bash
cd ~/MoboTerra-main
bash ./install.sh --no-start
```

The installer prepares Docker and host utilities, builds and checks the image, and installs the control command. ROS 2, ROMB and RViz are included in the image. No separate native ROS installation is needed. The `--no-start` option leaves the robot service stopped and disables boot startup.

If Mobotic supplies a validated Docker archive, use the matching project release, architecture, image tag and archive checksum instead of rebuilding. Follow the [installation guide](docker-autostart.md#install-the-same-release-on-multiple-pcs) for that procedure.

### Connect the robot

With the machine secured and under service supervision, connect its wired Ethernet and CAN interfaces.

In Ubuntu network settings, choose a static IPv4 address on the scanner subnet. Use an unused address and a /24 netmask (255.255.255.0). Leave the gateway empty on a dedicated robot link.

| Scanner subnet | Example PC address | Front-left scanner | Rear-right scanner |
| --- | --- | --- | --- |
| 192.168.1.0/24 | 192.168.1.200 | 192.168.1.5 | 192.168.1.6 |
| 192.168.2.0/24 | 192.168.2.199 | 192.168.2.5 | 192.168.2.6 |
| 192.168.3.0/24 | 192.168.3.200 | 192.168.3.5 | 192.168.3.6 |

These are examples, not mandatory host addresses. The service detects an eligible connected wired address and uses the corresponding scanner subnet. Wi-Fi is not a substitute. See the [new PC guide](../INSTALL_OTHER_PCS.md) if several wired addresses are present.

```bash
ip -br -4 addr
ip -details link show dev can0
sudo moboterra-ctl check
```

Startup configures the shared CAN link at 500 kbit/s. The configuration check does not access physical CAN or prove machine readiness.

Complete the checks in [section 9](#9-validation-and-customer-handover) before customer operation.

## 3. Starting and stopping

Run these commands on the Ubuntu robot PC. After installation, they work from any directory.

| Action | Command |
| --- | --- |
| Start software | `sudo moboterra-ctl start` |
| Check status | `sudo moboterra-ctl status` |
| Detailed service and image status | `sudo moboterra-ctl status --verbose` |
| Stop software | `sudo moboterra-ctl stop` |
| Enable startup at the next boot | `sudo moboterra-ctl enable` |
| Stop and disable boot startup | `sudo moboterra-ctl disable --now` |

Starting the service starts ROS and hardware monitoring; it does not enable the drives. Normal enable requires a new B2 request with neutral controls and the applicable readiness conditions.

Run only one control stack. The orderly software stop allows 45 seconds for shutdown and drive-disable verification. If disable cannot be verified, follow the independent machine stopping procedure. Use the approved hardware STOP control for an immediate stop.

### Understand the status display

The default status command summarizes the service, container, vehicle mode, motion permission, alerts and both batteries. Use the verbose option for systemd and image details.

A healthy container does not establish that the robot is ready to drive. Check the vehicle state, reported reasons and the physical machine. Missing telemetry is not evidence that a drive is stopped.

## 4. Manual driving

Switch on the radio using START, select MANUAL on RP1 and keep RP2 at Safety Enabled for normal driving. Make sure the operating area and steering sweep are clear.

With controls neutral, release B2 and press it once. Wait for initialization and steering alignment to finish. Steering can move during enabling or a return to neutral, even with zero traction.

| Control | Function |
| --- | --- |
| Right stick forward/backward | Forward and reverse motion |
| Left paddle left/right | Turn left or right while driving |
| Right stick sideways | Sideways motion in crab mode |
| RP1 | Select manual or autonomous operation |
| B1 | Hold for steering boost within configured limits |
| B2 | Request drive initialization and enable; not a stop toggle |
| RP2 | Safety selector; keep Safety Enabled for normal driving |
| STOP | Use the approved immediate stopping control |

See the [Word manual](../MoboTerra_user_manual.docx), page 3 of the 20 November 2026 revision, for the supplied remote-control illustration.

Return controls to neutral to stop. Let the robot stop before switching between turning and sideways motion. Returning to neutral can also command steering home.

## 5. Faults and recovery

Read the reported cause before attempting recovery.

```bash
sudo moboterra-ctl status
sudo moboterra-ctl ros topic echo --once /moboterra/vehicle/mode
sudo moboterra-ctl logs --lines 200
```

If ROS has not started, use the host log. For a CAN problem, inspect the link:

```bash
sudo moboterra-ctl logs --host --lines 100
sudo moboterra-ctl can
```

| Reported condition | First check |
| --- | --- |
| Software will not start | Host log, Docker, wired address and CAN adapter |
| Radio unavailable or controls not neutral | Radio link, STOP state and neutral controls |
| Battery not ready | Both packs, charger connection, HV and CAN |
| Scanner unavailable or protective field occupied | Scanner power, Ethernet and clear operating area |
| Drive feedback missing or startup failed | Drive power, CAN and reported drive fault |
| Disable not verified | Independent stopping procedure; contact service personnel |

After correcting the cause, keep controls neutral, release B2 and press it once. Wait until recovery is complete. A recovery attempt has a configured deadline of 20 seconds; a failed attempt requires a new request after its cause is corrected. Restored communication alone does not re-enable the drives. If the fault returns, keep the vehicle stopped and contact service personnel.

See [drive startup and recovery](drive_startup.md) for detailed readiness and fault information.

## 6. Configuration and software maintenance

The persistent robot configuration is in `src/mobotic_config/config/`. Start with [platform.yaml](../src/mobotic_config/config/platform.yaml) for geometry, hardware assignments and motion limits.

Only authorized technicians should change robot settings. Secure the robot, stop the software, back up the approved configuration, edit the intended source YAML and validate it:

```bash
sudo moboterra-ctl check
```

Central YAML changes take effect after a deliberate restart. Do not edit the generated `runtime/platform.yaml` or files inside the running container. The check validates software configuration, not physical behavior; verify changed settings under controlled commissioning conditions before returning the robot to service.

Code changes require an image rebuild. Changes to ROS message or service definitions also require rebuilding dependent applications.

For software updates, stop the stack, preserve the current settings and use the approved matching release. See [installation and updates](commands.md#installation-and-updates).

For image recovery, the service command `sudo moboterra-ctl rollback` checks and selects the previous installed image, retaining the current configuration and leaving ROS stopped. It does not restore source, calibration or firmware. Restore matching approved settings separately when necessary. See [configuration check and rollback](commands.md#configuration-check-and-rollback).

## 7. ROS monitoring and visualization

Use the supplied control command to run ROS 2 tools inside the container:

```bash
sudo moboterra-ctl ros node list
sudo moboterra-ctl ros topic list -t
sudo moboterra-ctl ros service list -t
```

The container must be running. Use the same ROS domain (42 by default) for external tools. The following topics are relative to the `/moboterra` namespace.

| Topic | Information |
| --- | --- |
| `vehicle/mode` | Mode, readiness, motion permission and fault reasons |
| `operator/state` | Radio inputs, connection and known STOP state |
| `wheel_modules/status` | Individual steering and traction drive status |
| `joint_states` | Measured values for all eight joints |
| `vehicle/measured_velocity` | Measured body velocity from wheel feedback |
| `vehicle/odom` | Wheel-derived pose and velocity |
| `battery/system_state` | Overall battery readiness, HV and minimum SOC |
| `battery/battery1/state` | First pack telemetry |
| `battery/battery2/state` | Second pack telemetry |
| `scanner/front_left/safety_zone_status` | Front scanner field status |
| `scanner/rear_right/safety_zone_status` | Rear scanner field status |
| `diagnostics` | Component health |

Battery pack `percentage` is a fraction (0 to 1); the new `percent` field reports a whole percentage (0 to 100). The aggregate uses `minimum_percentage` and `minimum_percent`. Integer value -1 means unavailable; unavailable floating-point measurements can be NaN. Low SOC below 20% is advisory in this configuration, not an automatic drive-enable block.

Joint positions are in radians, steering velocity in rad/s and traction velocity in wheel-contact m/s. Motor current is reported separately in `wheel_modules/status`. Associate records by name.

Open RViz from the logged-in robot desktop:

```bash
moboterra-ctl rviz
```

RViz uses the included robot description and transforms. Its fixed frame is `odom`. Missing valid feedback can prevent the odometry transform from appearing. Closing RViz does not stop the robot. Wheel odometry is not absolute localization and does not preserve a globally referenced pose across restart.

## 8. Modes and application commands

The supervisor selects the permitted command source and owns all final drive commands. External applications must use the public candidate inputs, not internal wheel command or management topics.

| Value | Mode | Function |
| --- | --- | --- |
| 0 | MANUAL | Radio control |
| 1 | AUTONOMOUS | Body velocity from `autonomy/cmd_vel` |
| 2 | KINEMATICOFF | Steering position and traction current from `autonomy/joint_setpoints` |
| 3 | SAFETY | Automatic safety state |
| 4 | ERROR | Automatic fault state |
| 255 | UNKNOWN | Initial monitoring/readiness unknown |

Only modes 0, 1 and 2 can be requested. A mode request is not drive enable or confirmation of a completed transition. Existing external publishers may supply fresh commands and cause motion when permission is granted.

Check `vehicle/mode`, including `current_mode`, `transition_in_progress`, `drives_enabled`, `motion_permitted` and `reason_codes`. Transitions require fresh measured standstill, normally for 0.25 seconds, and have a 10-second deadline. Both autonomous modes require a fresh RP2 Safety Enabled selection.

### Autonomy steering selection

| Value | Selection | Command rules |
| --- | --- | --- |
| 0 | STANDARD | Forward, sideways and yaw commands |
| 1 | CRAB | Translation only; yaw must be zero |
| 2 | ACKERMANN | Forward/reverse and bounded turning; sideways motion and rotation in place are not allowed |

Steering selection is separate from vehicle mode. It is not a request to enable drives. A new selection requires a completed standstill transition and fresh compatible commands afterward.

For message formats, service calls, timestamps, coordinate frames, command timeouts (0.25 seconds for candidate commands) and current-mode requirements, see the [ROS interface reference](ros_interface_manual.md). Integrators should validate applications in an isolated virtual environment before physical operation.

## 9. Validation and customer handover

A qualified technician must verify the installed software and configuration on the actual robot before operation. An image build, virtual test or healthy container is not physical acceptance evidence.

Record the robot identity, Git revision, Docker image ID, configuration revision, test date, results and responsible personnel.

- [ ] Verify approved software, configuration, CAN link and scanner network.
- [ ] Verify all eight drive IDs, directions, scaling and steering alignment.
- [ ] Verify both battery packs and scanner field status.
- [ ] Verify radio controls, communication loss and explicit B2 recovery.
- [ ] Verify independent STOP and STO functions using the approved machine test procedure.
- [ ] Verify single-instance startup, boot behavior and orderly drive disable.
- [ ] Verify applicable manual and application control functions under controlled conditions.
- [ ] Record all outstanding commissioning items and their disposition.

See [validation and handover](software_readiness.md) for the limits of software testing and commissioning requirements.

## Further information

- [Installation guide](docker-autostart.md)
- [Command reference](commands.md)
- [Four-module hardware configuration](four_module_setup.md)
- [ROS interface reference](ros_interface_manual.md)
- [Documentation index](README.md)
