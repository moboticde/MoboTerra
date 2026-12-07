# MoboTerra 2 – robot configuration

Applies to the stable software baseline of 3 December 2026 ([a59d6d7](https://github.com/moboticde/MoboTerra/commit/a59d6d78e356a57f831a92619f5cab9812c4b1bc)).

This guide explains where robot settings are stored, what the most important parameters mean and how an authorized technician can change and check them. You do not need to modify the ROS source code to change supported configuration settings.

## 1. Where the configuration is stored

Open the installed project folder on the Ubuntu robot PC. In this guide, the example folder is `~/MoboTerra-main`.

The central robot configuration is stored in:

```text
src/mobotic_config/config/
  platform.yaml
  supervisor.yaml
  driver.yaml
  kinematics.yaml
  manual_control.yaml
  battery.yaml
  scanners.yaml
  odometry.yaml
  diagnostics.yaml
```

| File | What it controls |
| --- | --- |
| [platform.yaml](../src/mobotic_config/config/platform.yaml) | Main robot profile: geometry, modules, CAN, motion limits, operator mapping and hardware addresses |
| [supervisor.yaml](../src/mobotic_config/config/supervisor.yaml) | Command supervision, readiness, transitions and warning policies |
| [driver.yaml](../src/mobotic_config/config/driver.yaml) | Drive communication, feedback and watchdog timing |
| [kinematics.yaml](../src/mobotic_config/config/kinematics.yaml) | ROMB adapter timing and minimum-speed setting |
| [manual_control.yaml](../src/mobotic_config/config/manual_control.yaml) | Operator processing, publication timing and input settings |
| [battery.yaml](../src/mobotic_config/config/battery.yaml) | Battery telemetry timing |
| [scanners.yaml](../src/mobotic_config/config/scanners.yaml) | Scanner communication and acquisition settings |
| [odometry.yaml](../src/mobotic_config/config/odometry.yaml) | Local wheel odometry, transforms and uncertainty settings |
| [diagnostics.yaml](../src/mobotic_config/config/diagnostics.yaml) | Diagnostic monitoring timing |

Shared geometry, hardware assignments and motion limits are derived from `platform.yaml` and passed to the relevant nodes. Do not duplicate those settings in the component YAML files. Conflicting shared values can cause configuration validation to fail.

The directory also contains `platform-four-micontrol.yaml`. The current standard deployment uses `platform.yaml`; do not switch to another profile without engineering review.

Other useful settings:

| File | Purpose |
| --- | --- |
| [config/raspberry-pi/ros.env](../config/raspberry-pi/ros.env) | ROS domain and log environment, also used by the Docker deployment |
| [config/raspberry-pi/live.rviz](../config/raspberry-pi/live.rviz) | RViz display configuration |
| `runtime/platform.yaml` | Generated scanner-network-adjusted profile; do not edit |

The persistent configuration is mounted into Docker. Changes to central YAML files take effect at a deliberate restart, without rebuilding the image. Never edit generated runtime files or files inside the running container to make permanent changes.

## 2. Robot motion parameters

The following settings are in the `motion_limits` section of `platform.yaml`. Values are those supplied in the stable source profile, not measured performance or certified safe operating limits.

| Parameter | Supplied value | Unit | Meaning |
| --- | ---: | --- | --- |
| `max_velocity_linear` | 2.0 | m/s | Maximum commanded body linear speed |
| `max_velocity_angular` | 1.51 | rad/s | Maximum commanded body yaw rate |
| `max_acceleration_linear` | 0.5 | m/s² | Linear command acceleration limit |
| `max_acceleration_angular` | 0.52 | rad/s² | Angular command acceleration limit |
| `max_steering_velocity` | 0.45 | rad/s | Normal steering output velocity limit |
| `steering_boost_velocity` | 0.9 | rad/s | Steering boost when B1 is held in manual operation |
| `steering_neutral_home_velocity` | 1.2 | rad/s | Steering return-home speed limit |
| `max_traction_velocity` | 2.0 | m/s | Individual wheel-contact speed limit |
| `max_traction_current` | 4.0 | A | Traction motor current command limit |

Body velocity and individual wheel-contact velocity are different limits. Wheel commands can be further constrained by steering strategy, acceleration, readiness and reduced-speed policies. Current-mode commands in KINEMATICOFF are not body-speed commands.

The two steering options in the supplied profile are:

| Parameter | Value | Meaning |
| --- | --- | --- |
| `steering_angle_limits_enabled` | false | Continuous steering targets |
| `steering_return_home_on_neutral` | true | Allows steering to return home after traction standstill |

These settings affect motion behavior. Keep the steering sweep clear, including when traction is stopped. Do not change steering limits, homing behavior, current limits or other machine-specific protective settings without engineering approval.

## 3. Example: reduce the configured body speed

This example illustrates changing `max_velocity_linear` from 2.0 to 1.0 m/s (7.2 to 3.6 km/h) in the persistent profile. It is not a recommendation for an approved operating speed and does not establish a safety-rated speed limit. A qualified technician must approve the change and confirm the resulting behavior.

### Step 1 – Stop the software and back up the settings

Secure the machine according to its independent stopping procedure and prevent unintended movement. Keep the work area clear. Stop the software and verify shutdown before making changes.

```bash
sudo moboterra-ctl stop
sudo moboterra-ctl status
```

From the project directory, create a timestamped backup outside the project:

```bash
cd ~/MoboTerra-main
backup="$HOME/moboterra-config-backup-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$backup"
cp -a src/mobotic_config/config "$backup/"
cp -a config/raspberry-pi/ros.env "$backup/"
printf 'Backup saved in %s\n' "$backup"
```

Keep a record of the backup location and the approved original values.

### Step 2 – Edit the source configuration

Open the persistent configuration in a text editor, for example:

```bash
nano src/mobotic_config/config/platform.yaml
```

Find the existing `motion_limits:` section and replace only the intended value.

Before:

```yaml
motion_limits:
  max_velocity_linear: 2.0
  max_velocity_angular: 1.51
  max_acceleration_linear: 0.5
```

After:

```yaml
motion_limits:
  max_velocity_linear: 1.0
  max_velocity_angular: 1.51
  max_acceleration_linear: 0.5
```

These are excerpts, not complete configuration files. Keep every other existing key. YAML indentation matters: use spaces, not tabs, and do not add a second `motion_limits` section.

In Nano, save with Ctrl+O, Enter, then exit with Ctrl+X.

### Step 3 – Validate the configuration

```bash
sudo moboterra-ctl check
```

Continue only if validation succeeds. This runs an isolated software configuration check without physical networking, CAN or robot startup. If it reports an error, correct the settings or restore the backup before restarting.

### Step 4 – Apply and inspect the change

With the robot secured and under qualified service supervision, start the software:

```bash
sudo moboterra-ctl start
sudo moboterra-ctl status
```

The service loads the updated configuration. The drives are not automatically enabled. With the container running, inspect the supervisor parameter:

```bash
sudo moboterra-ctl ros param get /moboterra/mobotic_supervisor max_velocity_linear
```

For this example, expect a value of 1.0. This verifies the loaded parameter, not the physical maximum speed. Record the change and verify the actual behavior under an approved controlled test before returning the robot to service.

## 4. Other important settings

The component YAML files use a ROS parameter structure:

```yaml
/**:
  ros__parameters:
    control_period: 0.05
```

The example is from `supervisor.yaml`. Keep the wrapper and indentation intact. The following tables are for understanding the supplied configuration, not instructions to relax supervision or protection.

### Supervisor settings

File: `supervisor.yaml`.

| Parameter | Supplied value | Meaning |
| --- | ---: | --- |
| `control_period` | 0.05 s | Supervisor control update period |
| `manual_timeout` | 0.25 s | Manual command freshness limit |
| `autonomy_timeout` | 0.25 s | Autonomous command freshness limit |
| `mode_transition_stop_duration` | 0.25 s | Required measured standstill duration during a transition |
| `mode_transition_timeout` | 10 s | Transition deadline |
| `reset_timeout` | 20 s | Recovery deadline |
| `minimum_battery_percentage` | 0.2 | Low-charge warning threshold (20%), advisory only |
| `warning_speed_limit` | 0.3 m/s | Absolute reduced-speed limit in the applicable scanner warning or restricted manual policy |

Timeouts and warning limits are part of the reviewed control policy. Changing them requires engineering approval and physical verification. The legacy `override_speed_scale` field is not the active reduced-speed limit.

### Component monitoring settings

| File | Parameter | Supplied value | Meaning |
| --- | --- | ---: | --- |
| `driver.yaml` | `feedback_request_period` | 0.1 s | Drive feedback request period |
| `driver.yaml` | `watchdog_timeout` | 0.1 s | Driver command watchdog |
| `driver.yaml` | `startup_timeout` | 15 s | Drive startup deadline |
| `kinematics.yaml` | `joint_feedback_timeout` | 0.35 s | Joint feedback freshness limit |
| `manual_control.yaml` | `joystick_timeout` | 0.25 s | Operator input freshness limit |
| `battery.yaml` | `telemetry_timeout` | 0.5 s | Battery telemetry freshness limit |
| `battery.yaml` | `publish_period` | 0.1 s | Battery publication period |
| `odometry.yaml` | `feedback_timeout` | 0.35 s | Odometry feedback freshness limit |
| `diagnostics.yaml` | `publish_period` | 0.5 s | Diagnostics publication period |

The PAIL radio mapping is defined under `operator.mapping` in `platform.yaml`. Some axis and button settings in `manual_control.yaml` belong to the optional USB joystick path. Do not use the USB mapping to change the installed PAIL controls.

## 5. Hardware geometry and communication

The physical hardware profile is in `platform.yaml`.

| Setting | Supplied value |
| --- | --- |
| `geometry.wheel_radius` | 0.325 m |
| `geometry.wheel_width` | 0.31 m |
| Steering gear ratio | 121:1 |
| Traction gear ratio | 42:1 |
| `frames.base` / `frames.odom` | `base_link` / `odom` |
| Drive and battery CAN interface | `can0` |
| CAN bitrate | 500000 bit/s |

The `modules` section defines each wheel's position, mounting orientation, joint names and controller IDs. Battery participants, PAIL mapping and scanner positions are also defined in this profile.

These values must match the installed hardware. Incorrect geometry, signs, encoder scaling or controller IDs can cause incorrect motion and feedback. Do not change these parameters as part of normal customer operation. See [four-module hardware configuration](four_module_setup.md) and [controller object mapping](controller_object_mapping.md) for engineering details.

For the standard Docker deployment, the scanner host address and scanner subnet are selected from the connected robot-facing Ethernet interface at startup. Configure the PC network using the [installation guide](docker-autostart.md#4-configure-the-robot-ethernet-connection) rather than editing the generated runtime profile. Changing the source scanner IP alone does not override managed network selection.

## 6. ROS domain and namespace

The supplied source profile uses namespace `/moboterra`. The stable release's ROS environment file contains `ROS_DOMAIN_ID=43`. An installed machine may use another domain if configured during installation.

To check the persistent domain on the PC:

```bash
cd ~/MoboTerra-main
grep '^export ROS_DOMAIN_ID=' config/raspberry-pi/ros.env
```

For a running system, open the correctly sourced container environment:

```bash
sudo moboterra-ctl shell
printenv ROS_DOMAIN_ID
exit
```

External ROS applications must use the same domain and matching message definitions. A domain ID separates discovery groups; it is not an access-control mechanism.

An authorized integrator may change the domain in `config/raspberry-pi/ros.env` while the stack is stopped, using an agreed domain ID from 0 to 232. The installer also supports `--ros-domain-id ID` when performing an approved installation. After editing the environment file, restart the stack and verify connectivity from the external application. Do not change the robot namespace without reviewing all topic, service and TF references.

## 7. Check which parameters are loaded

The following read-only commands require the robot container to be running:

```bash
sudo moboterra-ctl ros node list
sudo moboterra-ctl ros param list /moboterra/mobotic_supervisor
sudo moboterra-ctl ros param get /moboterra/mobotic_supervisor max_velocity_linear
sudo moboterra-ctl ros param dump /moboterra/mobotic_supervisor
```

Use the actual node name and parameter name. Some node parameters are derived from the central profile or passed to the node at launch; the YAML filename is not a node name.

These commands inspect the running state. Use the persistent YAML files for approved permanent changes rather than `ros2 param set`. Not every parameter supports live modification, and live changes do not replace the validated source configuration.

## 8. When a restart or rebuild is needed

| Change | Required action |
| --- | --- |
| Central robot or component YAML | Stop, back up, edit, validate and deliberately restart |
| ROS domain in `ros.env` | Stop, edit and restart; update external applications |
| PC network settings | Apply Ubuntu network configuration, then restart the stack |
| RViz display settings | Reopen RViz with the updated display file |
| ROS node source code | Build and reinstall the approved Docker image |
| ROS message or service definitions | Rebuild image and affected external applications |

Use the [installation guide](docker-autostart.md) for an approved image update. Never run two hardware stacks at the same time.

## 9. Restore a previous configuration

If a configuration change fails, secure the machine and stop the software. Restore the original backed-up file before running the configuration check again.

For example, after changing only `platform.yaml`, replace `BACKUP_FOLDER` below with the actual backup folder created in section 3:

```bash
sudo moboterra-ctl stop
cd ~/MoboTerra-main
cp "$HOME/BACKUP_FOLDER/config/platform.yaml" src/mobotic_config/config/platform.yaml
sudo moboterra-ctl check
```

Restart only after validation succeeds and the machine is ready for controlled startup. Verify the restored values and record the result.

The `moboterra-ctl rollback` command selects the previous installed Docker image; it does not restore YAML files, calibration or firmware. Keep the matching approved configuration with each software release.

## Further information

- [Operating manual](customer_manual.md)
- [Installation on a new PC](docker-autostart.md)
- [Software architecture](software_architecture.md)
- [Command reference](commands.md)
- [ROS interface reference](ros_interface_manual.md)
- [Documentation index](README.md)
