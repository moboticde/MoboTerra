# Raspberry Pi 4 light – operation and ROS interfaces

Applies to the [27 November 2026 light ARM64 release](README.md). Use its own source definitions and configuration rather than the December 3 full-release values.

## 1. Daily commands

| Task | Command |
| --- | --- |
| Start | `sudo moboterra-ctl start` |
| Stop | `sudo moboterra-ctl stop` |
| Service and image status | `sudo moboterra-ctl status` |
| ROS logs | `sudo moboterra-ctl logs --lines 200` |
| Host startup logs | `sudo moboterra-ctl logs --host --lines 100` |
| Inspect CAN | `sudo moboterra-ctl can` |
| Validate configuration | `sudo moboterra-ctl check` |
| List ROS nodes | `sudo moboterra-ctl ros node list` |

This revision has the older status command, which reports systemd and Docker state; it does not provide the newer battery/vehicle summary or `status --verbose`. Use ROS feedback topics for readiness and battery data.

For normal manual operation, use MANUAL with RP2 Safety Enabled, neutral controls and a fresh B2 request when the area is clear and the applicable readiness conditions are met. B2 initializes/enables; pressing it again does not disable drives. Keep clear of the steering sweep, including at zero traction. Use the independent hardware STOP and STO procedure for immediate physical stopping. Do not bypass readiness checks to restore motion.

## 2. Configuration differences

The main profile is `src/mobotic_config/config/platform.yaml` in the Pi4 checkout. The other component YAML files are in the same directory. ROS environment settings are in `config/raspberry-pi/ros.env`.

| Supplied setting | Pi4 value |
| --- | --- |
| ROS domain | 42 |
| Linear body velocity | 2.0 m/s |
| Angular body velocity | 1.51 rad/s |
| Linear acceleration | 0.5 m/s² |
| Angular acceleration | 0.52 rad/s² |
| Normal steering output velocity | 0.3 rad/s |
| B1 steering boost | 0.6 rad/s |
| Neutral-home steering velocity | 1.2 rad/s |
| Wheel radius | 0.325 m |
| Traction / steering gear ratios | 42:1 / 121:1 |
| CAN | can0, 500000 bit/s |
| Supervisor manual/autonomy timeout | 0.25 s |
| Reduced-speed warning cap | 0.3 m/s |
| Low SOC warning | Below 20%, advisory |

These are source configuration values, not measured physical performance or approved safe limits. The December 3 full release uses different steering speed settings and domain. Do not overwrite the Pi4 configuration with main's values.

For authorized configuration changes, secure and stop the robot, back up persistent YAML and ROS environment, edit the approved setting, run `sudo moboterra-ctl check` and deliberately restart only after validation. The generated runtime profile is not the persistent configuration. Machine-specific geometry, limits, controller scaling and readiness policy require engineering review.

Sources: [platform.yaml](https://github.com/moboticde/MoboTerra/blob/d7f9b3abd98e0b4013e2b21fdd2bbadd69b133f6/src/mobotic_config/config/platform.yaml), [supervisor.yaml](https://github.com/moboticde/MoboTerra/blob/d7f9b3abd98e0b4013e2b21fdd2bbadd69b133f6/src/mobotic_config/config/supervisor.yaml), [ros.env](https://github.com/moboticde/MoboTerra/blob/d7f9b3abd98e0b4013e2b21fdd2bbadd69b133f6/config/raspberry-pi/ros.env).

## 3. ROS monitoring

The default namespace is `/moboterra` and supplied ROS domain is 42. Check the actual domain with the sourced container shell:

```bash
sudo moboterra-ctl shell
printenv ROS_DOMAIN_ID
ros2 topic list -t
exit
```

An external ROS 2 Jazzy computer must use the installed domain, compatible DDS networking and the matching message definitions from the pinned Pi4 source.

| Relative topic | Meaning |
| --- | --- |
| vehicle/mode | Effective mode, readiness, drive enable, motion permission and reasons |
| operator/state | Operator readiness and control state |
| joint_states | Measured steering/traction joint feedback |
| wheel_modules/status | Per-module drive state |
| vehicle/measured_velocity | ROMB-calculated measured body velocity |
| battery/battery1/state | Battery 1 telemetry |
| battery/battery2/state | Battery 2 telemetry |
| battery/system_state | Aggregate pack readiness |
| scanner/front_left/scan | Front-left laser data |
| scanner/rear_right/scan | Rear-right laser data |
| scanner/front_left/safety_zone_status | Front-left field monitoring |
| scanner/rear_right/safety_zone_status | Rear-right field monitoring |
| diagnostics | Component diagnostics |

For example:

```bash
sudo moboterra-ctl ros topic echo --once /moboterra/vehicle/mode
sudo moboterra-ctl ros topic echo --once /moboterra/vehicle/measured_velocity
sudo moboterra-ctl ros topic echo --once /moboterra/battery/system_state
```

Battery `percentage` and `minimum_percentage` are fractions from 0 to 1 (0.75 means 75%). The newer whole-percent fields `percent` and `minimum_percent` are **not present** in the documented Pi4 release. Invalid floating telemetry may be NaN. Low SOC is advisory, while missing/stale/invalid pack data, HV loss, applicable faults and charging conditions can block readiness.

## 4. Application commands

The supervisor owns final motion and drive-management commands. The following candidate inputs and public services remain available:

| Interface | Purpose |
| --- | --- |
| autonomy/cmd_vel | Body-velocity candidate, TwistStamped, mode 1 |
| autonomy/joint_setpoints | Joint candidate, JointState, mode 2 |
| vehicle/set_mode | Select MANUAL 0, AUTONOMOUS 1 or KINEMATICOFF 2 |
| set_steering | Select STANDARD 0, CRAB 1 or ACKERMANN 2 |
| wheel_modules/enable_drives | Supervised B2-equivalent request |
| wheel_modules/clear_errors | Supervised fault recovery |

Body candidates require fresh source timestamps and the configured body frame `base_link`. Linear velocities use m/s; yaw uses rad/s. The supervisor checks mode, readiness and command freshness. Do not publish directly to the internal final-command or management topics. Service acceptance is not completion; monitor `vehicle/mode` and keep independent stop functions effective.

For exact contracts use the [Pi4 source interface reference](https://github.com/moboticde/MoboTerra/blob/d7f9b3abd98e0b4013e2b21fdd2bbadd69b133f6/docs/ros_interface_manual.md) and [Pi4 message/service definitions](https://github.com/moboticde/MoboTerra/tree/d7f9b3abd98e0b4013e2b21fdd2bbadd69b133f6/src/mobotic_interfaces). The generic interface reference in that older source also lists full-runtime visualization and odometry interfaces; those are not available in the light image.

## 5. Expected omissions and troubleshooting

The light runtime intentionally does not run RViz, robot state publisher, odometry or TF publishers. The image excludes the robot description and odometry packages. Missing `vehicle/odom`, `tf` or `tf_static` is expected, not a startup fault. Do not run `moboterra-ctl rviz` on this image or start a second hardware stack to obtain these interfaces.

If the service fails, check host logs, wired Ethernet and CAN. If motion is blocked, inspect `vehicle/mode`, then the indicated operator, battery, drive or scanner feedback. The configured recovery deadline is 20 seconds; correct the reported cause before a new B2 request. Restored communication does not automatically re-enable drives.

If CPU or memory consumption is a concern, inspect the host and container without changing motion settings:

```bash
free -h
uptime
sudo docker stats --no-stream moboterra-current-stack
```

Collect the image identity, exact source revision, status, logs and affected feedback for service personnel. No physical Pi4 performance figures or acceptance results are asserted here.

Sources: [Pi4 host CLI](https://github.com/moboticde/MoboTerra/blob/d7f9b3abd98e0b4013e2b21fdd2bbadd69b133f6/deploy/host/moboterra_ctl.py), [light runtime checks](https://github.com/moboticde/MoboTerra/blob/d7f9b3abd98e0b4013e2b21fdd2bbadd69b133f6/deploy/checks/check_runtime.py), [original Pi4 guide](https://github.com/moboticde/MoboTerra/blob/d7f9b3abd98e0b4013e2b21fdd2bbadd69b133f6/docs/pi4-light.md).
