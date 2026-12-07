# MoboTerra 2 – ROS interface reference

Applies to the stable software baseline of 3 December 2026 ([a59d6d7](https://github.com/moboticde/MoboTerra/commit/a59d6d78e356a57f831a92619f5cab9812c4b1bc)).

This guide is for developers connecting an external ROS 2 application to the four-module robot. MoboTerra provides supervised vehicle control and measured feedback, not route planning or autonomous navigation.

Names in the reference tables are relative to `/moboterra`. Check the installed message definitions before integration; updating source does not update an already-built Docker image.

Use [the customer manual](customer_manual.md) for operation and
[the command reference](commands.md#enter-the-current-ros-environment) to enter
the correctly sourced container environment.


## Quick start for application developers

### 1. Connect to the ROS system

| Setting | Supplied release |
| --- | --- |
| ROS distribution | ROS 2 Jazzy |
| Namespace | `/moboterra` |
| ROS domain | 43 in the supplied source; check the installed value |
| Body frame | `base_link` |
| Local odometry frame | `odom` |
| Transport | Managed stack uses Fast DDS over UDPv4 |

The robot PC runs the complete ROS stack inside Docker. An external ROS computer needs compatible ROS message definitions, the same domain and a network that permits ROS discovery and data exchange. Use compatible DDS settings and reviewed network permissions; matching the domain alone does not guarantee discovery or enforce access control. Synchronize clocks before sending stamped commands.

On the running robot PC, inspect the installed environment:

```bash
sudo moboterra-ctl shell
printenv ROS_DOMAIN_ID
ros2 node list
exit
```

On an external, already sourced ROS 2 Jazzy workspace with the matching [mobotic_interfaces package](../src/mobotic_interfaces), set the domain to the actual installed value. For example, if it is 43:

```bash
export ROS_DOMAIN_ID=43
ros2 topic list -t
ros2 service list -t
ros2 interface show mobotic_interfaces/msg/VehicleModeState
ros2 topic echo --once /moboterra/vehicle/mode
```

If no robot topics appear, first check the running service, domain, network reachability, DDS discovery and interface versions. Do not start a second hardware stack.

### 2. Choose the correct interfaces

| Application task | Interface |
| --- | --- |
| Request vehicle mode | `vehicle/set_mode` service |
| Select autonomy steering | `set_steering` service |
| Send a body-velocity candidate | `autonomy/cmd_vel` topic (mode 1) |
| Send steering/current candidates | `autonomy/joint_setpoints` topic (mode 2) |
| Check whether motion is permitted | `vehicle/mode` topic |
| Read measured motion | `vehicle/measured_velocity`, `vehicle/odom` |
| Monitor hardware | `wheel_modules/status`, battery and scanner topics |

Prefix relative names with `/moboterra/`. External applications should publish only to the appropriate autonomy candidate topic, not the driver's internal command topics.

### 3. Integrate in a controlled environment

First validate discovery, message formats, timestamps, mode changes, command loss and feedback in an isolated virtual stack. For physical operation, use an approved test procedure, a clear work area and independent machine stopping functions.

- Stop external motion publishers before requesting a source or steering change.
- Request only the intended mode and steering policy, using the [public services](#public-services).
- Check service acceptance, then wait for the corresponding transition to finish on `vehicle/mode`.
- Drive enable is a separate supervised request. Check fresh readiness, applicable radio/safety conditions and motion permission before supplying motion candidates.
- While operating, continue monitoring status and publish only fresh compatible commands.
- On loss of permission, stale feedback or an unexpected mode, stop issuing motion candidates and follow the approved stopping/recovery procedure.

A mode request or service acceptance alone is not permission to move. An already-running publisher may cause motion after a transition completes. A zero command, missing feedback or expired command does not prove physical standstill.

## Ownership and command routing

```text
operator/cmd_vel or autonomy/cmd_vel
                |
                v
            supervisor
                | vehicle/cmd_vel
                v
        ROMB and adapter <----- joint_states ----- driver
                |
                | kinematics/joint_setpoints
                v
            supervisor <----- autonomy/joint_setpoints in mode 2
                |
                | wheel_modules/command
                v
              driver ---- CAN ---- miControl drives
```

The supervisor is the sole final motion authority in this supervised stack.
It also owns `wheel_modules/operation_command` for enable, disable and reset
transactions. External applications publish only to the intended candidate
inputs. They must not publish to internal kinematics, final-command or management
topics. Deployment-specific DDS permissions remain necessary to enforce access
between independently running applications.

Measured `joint_states` feed ROMB direct kinematics, which publishes
`vehicle/measured_velocity`. Wheel odometry integrates that measured velocity
and publishes `vehicle/odom` and the odometry transform. Commanded velocity is
not an odometry measurement.

## Public topic reference

| Relative topic | Message type | Purpose |
| --- | --- | --- |
| `operator/cmd_vel` | `geometry_msgs/msg/TwistStamped` | Operator body-velocity candidate |
| `operator/state` | `mobotic_interfaces/msg/OperatorState` | Connection, physical/source inputs, neutral and known STOP state |
| `operator/mode_request` | `mobotic_interfaces/msg/VehicleModeRequest` | Operator request for mode 0 or 1 |
| `autonomy/cmd_vel` | `geometry_msgs/msg/TwistStamped` | Application body-velocity candidate in AUTONOMOUS |
| `autonomy/joint_setpoints` | `sensor_msgs/msg/JointState` | Application steering/current candidate in KINEMATICOFF |
| `vehicle/mode` | `mobotic_interfaces/msg/VehicleModeState` | Authoritative effective mode, readiness and recovery |
| `joint_states` | `sensor_msgs/msg/JointState` | Complete measured steering and traction joint values |
| `wheel_modules/status` | `mobotic_interfaces/msg/WheelModuleStatusArray` | Four named module records with per-drive status |
| `vehicle/measured_velocity` | `geometry_msgs/msg/TwistStamped` | Measured body velocity |
| `vehicle/odom` | `nav_msgs/msg/Odometry` | Wheel-derived pose, velocity and covariance |
| `battery/system_state` | `mobotic_interfaces/msg/BatterySystemState` | Aggregate pack readiness, HV, faults and minimum SOC |
| `battery/<id>/state` | `mobotic_interfaces/msg/BatteryPackState` | Individual pack measurements for `battery1` and `battery2` |
| `battery/state` | `mobotic_interfaces/msg/BatteryPackState` | Alias for the primary pack |
| `scanner/<location>/scan` | `sensor_msgs/msg/LaserScan` | Laser ranges; locations are `front_left` and `rear_right` |
| `scanner/<location>/safety_zone_status` | `mobotic_interfaces/msg/ScannerSafetyState` | Direct scanner evaluation-path information and validity |
| `diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Component condition and fault details |
| `tf`, `tf_static` | `tf2_msgs/msg/TFMessage` | Namespaced dynamic and static transforms |

## Vehicle status: fields to monitor

Inspect the authoritative status from the robot PC:

```bash
sudo moboterra-ctl ros topic echo /moboterra/vehicle/mode
```

| Field | Meaning |
| --- | --- |
| `current_mode` | Effective mode, including SAFETY, ERROR and UNKNOWN |
| `selected_mode` / `requested_mode` | Selected source and requested source |
| `transition_in_progress` | Vehicle or steering transition is active |
| `steering_mode` / `requested_steering_mode` | Active and requested autonomy steering selection |
| `steering_transition_in_progress` | Steering transition is active |
| `readiness_known` / `ready_to_drive` | Readiness evidence and drive readiness |
| `drives_enabled` | Reported drive enable state |
| `motion_permitted` | Supervisor motion permission |
| `safety_stop_active` / `error_active` | Safety or fault state |
| `reset_in_progress` / `reset_result` | Recovery progress and result |
| `reason_codes` / `status_message` | Machine-readable reasons and human-readable explanation |

Subscribe continuously and check freshness. A previously received positive state must not be used indefinitely. See the [complete message definition](../src/mobotic_interfaces/msg/VehicleModeState.msg).

## Internal topic reference

| Relative topic | Message type | Publisher and consumer |
| --- | --- | --- |
| `vehicle/cmd_vel` | `geometry_msgs/msg/TwistStamped` | Supervisor to ROMB adapter |
| `kinematics/joint_setpoints` | `sensor_msgs/msg/JointState` | Kinematics candidate back to supervisor |
| `wheel_modules/command` | `mobotic_interfaces/msg/WheelModuleCommandArray` | Supervisor final motion array to driver |
| `wheel_modules/operation_command` | `mobotic_interfaces/msg/WheelModuleOperationCommand` | Supervisor drive-management transaction to driver |
| `internal/component_health` | `mobotic_interfaces/msg/ComponentHealthArray` | Required component freshness and health to supervisor |
| `can_rx`, `can_tx` | `can_msgs/msg/Frame` | Drive/shared CAN receive and transmit |
| `battery_can/can_rx` | `can_msgs/msg/Frame` | Battery monitor's receive-only ROS transport on the shared physical `can0` |

The battery application is receive-only. That does not make the shared physical
CAN link listen-only; the drive and operator paths need normal transmission.
The current deployment does not configure `can1`.

## Modes and transition behavior

| Value | Mode | Meaning |
| --- | --- | --- |
| 0 | MANUAL | Selects the operator path with the configured manual steering policy |
| 1 | AUTONOMOUS | Selects body velocity from `autonomy/cmd_vel` through kinematics |
| 2 | KINEMATICOFF | Selects steering position and traction current from `autonomy/joint_setpoints` |
| 3 | SAFETY | Automatic safety stop state; not selectable |
| 4 | ERROR | Automatic latched fault state; not selectable |
| 255 | UNKNOWN | Initial readiness or monitoring not established |

`selected_mode` retains the operating source; `requested_mode` identifies a
pending transition. `current_mode` includes effective SAFETY, ERROR and UNKNOWN.
ERROR takes display precedence over SAFETY, while `safety_stop_active` still
reports an overlapping stop. Do not interpret the mode number alone as permission
to move. Read `readiness_known`, `ready_to_drive`, `drives_enabled`,
`motion_permitted`, `transition_in_progress`, `error_active` and `reason_codes`.

The supervisor starts with drives disabled and waits for a new B2 enable request.
External readiness returning alone does not enable drives. B2 uses
`wheel_modules/enable_drives`; while disabled it requests supervised recovery and
initialization. While enabled or initializing, another B2 press does not toggle
off or cancel the request. The supplied profile enables at measured steering angles with zero traction. After recovery, neutral-return steering may move even with traction stopped. See [drive startup](drive_startup.md).

Mode transitions stop the outgoing source, discard buffered commands and require
fresh body and all-joint standstill, normally sustained for 0.25 seconds. The
configured transition deadline is 10 seconds. A timeout latches a fault. A newly
selected source needs new valid commands after the authority boundary. An
already-running external publisher can provide those new commands and cause
motion when readiness permits.

RP1/U5 high requests MANUAL and low requests AUTONOMOUS. The first complete
receiver sample primes the switch without issuing a mode request. An unchanged
switch does not repeatedly override a service-selected mode. Both autonomous
modes require a fresh valid RP2 Safety Enabled selector in the current profile.

### Autonomy steering selection

`/moboterra/set_steering` (`mobotic_interfaces/srv/SetSteeringMode`) selects
the steering policy for AUTONOMOUS `autonomy/cmd_vel` commands:

| `mode` | Selection | Accepted body velocities |
| --- | --- | --- |
| 0 | STANDARD | Combined `linear.x`, `linear.y` and `angular.z`; startup default |
| 1 | CRAB | Forward, sideways or diagonal translation; `angular.z = 0` |
| 2 | ACKERMANN | Forward/reverse with turning; `linear.y = 0`, bounded curvature, no rotation in place |

ACKERMANN requires `abs(angular.z) <= abs(linear.x) * max_curvature`, where
`max_curvature = 1 / max(abs(wheel_x) + abs(wheel_y))` over the configured wheel
positions, in 1/m. This is the same geometry-derived curvature envelope as manual
Ackermann steering. Input checks allow an absolute numerical tolerance of `1e-9`;
the outgoing velocity still has zero forbidden components and respects the
curvature bound during acceleration, reversing and deceleration.
ACKERMANN uses coupled forward/yaw ramps and passes through zero commanded
velocity before reversing direction, preserving both acceleration limits and
the curvature envelope.

The service request contains `uint8 mode`. The response contains `accepted`,
`transition_started`, `active_mode` and `message`. An accepted change stops the
outgoing command, verifies fresh body and all-joint standstill for 0.25 seconds,
then commits the selection. Until completion, `active_mode` remains the previous
selection. The existing 10-second transition deadline applies; a timeout retains
the previous selection and latches a fault. Commands and pending kinematics
results from before completion are discarded. New valid commands are required
afterward; an already-running publisher can supply them and cause motion.

Observe `vehicle/mode.steering_mode`, `requested_steering_mode`, and
`steering_transition_in_progress`; `transition_in_progress` covers either a
vehicle-source change or a steering change. Repeating the active selection is a
no-op; repeating the pending selection reports it in progress. Conflicting
requests and requests during fault recovery are rejected. Selection is also
available in MANUAL after fresh measured standstill, using the same transition
sequence to preselect the next autonomous policy. It does not change manual
joystick steering. KINEMATICOFF rejects steering-selection requests.

An incompatible autonomous command revokes the previous candidate and pending
motion results and requests a controlled stop. It is not silently converted into
another path. `AUTONOMY_STEERING_COMMAND_REJECTED` appears in `reason_codes`, with
the specific cause in `status_message`. This is a command inhibition, not a
latched drive fault; a fresh compatible command clears it. Safety/readiness loss
continues to use the existing stop and drive-enable policy.

Selection remains across vehicle-mode changes and recovery, and returns to
STANDARD on supervisor restart. It does not enable drives or select AUTONOMOUS.
All safety, RP2, speed, acceleration, feedback and command-freshness checks remain.
Rebuild the image/native workspace and applications using `VehicleModeState` for
the new service and extended status message before deployment; see
[installation and updates](commands.md#installation-and-updates).

## Candidate command contracts

Body-velocity candidates use a valid nonzero current source timestamp and the
configured body frame, `base_link`. Linear velocities are m/s and yaw rate is
rad/s. The supervisor does not transform vectors from `map` or `odom`. Empty,
incorrect, future or expired frames/stamps and non-finite values are rejected.
Operator/autonomy candidate expiry is 0.25 seconds in the current configuration.

### Body-velocity example (AUTONOMOUS)

The public candidate topic is `/moboterra/autonomy/cmd_vel` with message type `geometry_msgs/msg/TwistStamped`.

| Component | Unit | Meaning |
| --- | --- | --- |
| `twist.linear.x` | m/s | Forward/reverse |
| `twist.linear.y` | m/s | Sideways translation |
| `twist.angular.z` | rad/s | Yaw rate |

Set unused components to zero. STANDARD accepts combined planar translation and yaw; CRAB and ACKERMANN have additional constraints described above. For ACKERMANN the supplied wheel positions give a curvature bound of approximately 0.746 1/m.

Use a new current timestamp for each message. For example, the following Python fragment constructs a **zero-velocity** candidate in an already initialized ROS 2 node. It deliberately does not enable drives, request a mode, or publish a moving command.

```python
from geometry_msgs.msg import TwistStamped

publisher = node.create_publisher(
    TwistStamped, '/moboterra/autonomy/cmd_vel', 1
)

def publish_zero_candidate():
    msg = TwistStamped()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = 'base_link'
    # All linear and angular components remain zero.
    publisher.publish(msg)
```

In an isolated integration test, the application may call the function periodically, for example every 0.05 s (20 Hz). This is an example publication rate, not a required fixed rate. The supplied supervisor expires candidates after 0.25 s; transport delay and clock synchronization matter. Do not continually refresh a stale planner result. A zero candidate is not an emergency stop.

### Joint candidates (KINEMATICOFF)

KINEMATICOFF input is a stamped `JointState` containing each of the eight joint
names exactly once, with complete finite position, velocity and effort arrays:

| Joint family | Position | Velocity | Effort |
| --- | --- | --- | --- |
| Steering | Target angle in rad | Nonnegative profile speed in rad/s | Zero |
| Traction | Finite placeholder; not a traction position command | Zero | Signed motor current in A |

Use a fresh nonzero timestamp. Set `header.frame_id` to `base_link` for consistency with the vehicle interface; the current joint-candidate validator checks timestamps, joint names and arrays rather than the frame string. The supplied profile defines these joint names:

| Module | Steering joint | Traction joint |
| --- | --- | --- |
| Front left | `front_left_steering` | `front_left_traction` |
| Front right | `front_right_steering` | `front_right_traction` |
| Rear left | `rear_left_steering` | `rear_left_traction` |
| Rear right | `rear_right_steering` | `rear_right_traction` |

Every name must occur exactly once, with the three arrays aligned to the name array. This interface is intended for experienced integrators; validate it in virtual testing before any physical use. Steering positions are not traction positions, and amperes are not wheel speeds.

This mode bypasses inverse kinematics for commands. Measured feedback and
supervision remain active. Native traction mode changes require measured
standstill and verified controller readback. MANUAL/AUTONOMOUS use miControl
velocity mode; KINEMATICOFF uses its current mode. Reduced-speed warnings inhibit
current-mode motion rather than treating amperes as a speed. Zero current is not
proof of physical stopping.

## Final command and measured feedback

`WheelModuleCommandArray` includes `header`, `source_stamp`,
`supervisor_instance`, `authority_generation`, `selected_mode`, `purpose` and
one record for each configured module. The driver independently checks authority,
mode, freshness, completeness and limits.

| Module field | Meaning |
| --- | --- |
| `name` | Configured module name |
| `steering_position` | Target in controller steering coordinates, rad |
| `steering_profile_velocity` | Nonnegative profile speed, rad/s |
| `traction_velocity` | Wheel-contact speed, m/s, in velocity modes |
| `traction_current_control` | True only for current-mode traction commands |
| `traction_current` | Motor current, A; zero in velocity modes |

`purpose` distinguishes MOTION, CONTROLLED_STOP and HOLD. Enable and reset
remain separate management operations. A HOLD or zero command does not replace
the independent hardware stop.

Measured `joint_states` contains all eight joints. Position is radians for
steering and traction rotation. Steering velocity is rad/s; traction velocity
is wheel-contact m/s. `effort` is empty. Use names to associate array values;
do not assume a transport array order.

`wheel_modules/status` contains separate steering and traction `DriveStatus`
records with controller-reported RMS current in amperes and `current_known`.
The miControl SDO is `0x3113:00` for traction and `0x3262:01` for steering.
Both values are decoded as signed little-endian milliamperes. Check
`current_known` and `current_stamp` when consuming these background readings.
The driver expires current samples after two active diagnostic poll periods.
Native state, mode and fault values have separate freshness checks. Module flags
include `startup_pending`, `startup_complete`, `startup_failed`, `position_valid`,
`feedback_fresh`, `enabled` and reset acknowledgement. A last-known zero fault
code or `enabled=false` alone is not fresh health or standstill proof.

## Battery and sensor feedback

The current release publishes both individual pack and aggregate battery state. Read the corresponding topics rather than inferring readiness from a single pack.

| Topic | What to use it for |
| --- | --- |
| `battery/battery1/state` | Individual battery 1 measurements |
| `battery/battery2/state` | Individual battery 2 measurements |
| `battery/system_state` | Readiness and lowest SOC across configured packs |
| `battery/state` | Compatibility alias for the primary pack (battery1) |

Individual [BatteryPackState](../src/mobotic_interfaces/msg/BatteryPackState.msg) fields:

| Field | Unit / meaning |
| --- | --- |
| `voltage` | V |
| `current` | A; negative when discharging |
| `percentage` | Fraction from 0 to 1 |
| `percent` | Rounded whole percentage from 0 to 100; -1 unavailable |
| `power_supply_status` | Supply/charge state code |
| `power_supply_health` | Health code |
| `present` | Pack presence/HV status indication |
| `location` | Pack identifier/location |

Aggregate [BatterySystemState](../src/mobotic_interfaces/msg/BatterySystemState.msg) fields:

| Field | Meaning |
| --- | --- |
| `communication_ok` | Aggregate communication condition |
| `system_ready` | Battery-system readiness |
| `high_voltage_connected` | Aggregate HV connection condition |
| `minimum_percentage` | Lowest pack SOC as a fraction |
| `minimum_percent` | Lowest pack SOC as a whole percent; -1 unavailable |
| `stale_batteries` / `faulted_batteries` | IDs of affected packs |
| `status_message` | Readable readiness detail |

For example, fractional SOC 0.75 corresponds to 75%. Unavailable floating-point measurements may be NaN; do not convert unavailable data to zero charge or treat it as healthy. Rebuild subscribers against the current interface definitions to use the new integer fields. Low SOC below 20% is advisory in this profile, whereas invalid/stale data, applicable faults, HV loss and charging conditions can block readiness.

For scanners, use `scanner/<location>/scan` for range measurements and `scanner/<location>/safety_zone_status` for monitored evaluation-path status and validity. Laser ranges alone are not protective-field status. Neither ROS topic replaces independent safety hardware.

## Public services

| Relative service | Type | Purpose |
| --- | --- | --- |
| `vehicle/set_mode` | `mobotic_interfaces/srv/SetVehicleMode` | Request 0, 1 or 2 |
| `set_steering` | `mobotic_interfaces/srv/SetSteeringMode` | Autonomy steering: 0 STANDARD (default), 1 CRAB, 2 ACKERMANN |
| `wheel_modules/enable_drives` | `std_srvs/srv/Trigger` | B2-equivalent initialize/enable request |
| `wheel_modules/clear_errors` | `std_srvs/srv/Trigger` | Separate supervised fault-recovery transaction |
| `vehicle/reset_odometry` | `std_srvs/srv/Trigger` | Reset local wheel odometry with measured standstill |

### Service request and response

| Service | Request | Response |
| --- | --- | --- |
| `vehicle/set_mode` | `requested_mode` (0, 1 or 2) | `accepted`, `transition_started`, `current_mode`, `message` |
| `set_steering` | `mode` (0, 1 or 2) | `accepted`, `transition_started`, `active_mode`, `message` |
| Trigger services | Empty request | `success`, `message` |

The exact definitions are [SetVehicleMode.srv](../src/mobotic_interfaces/srv/SetVehicleMode.srv) and [SetSteeringMode.srv](../src/mobotic_interfaces/srv/SetSteeringMode.srv). The [command reference](commands.md#select-an-operating-mode) contains service-call examples and [steering selection commands](commands.md#select-autonomy-steering). Read the resulting state rather than treating a response as completion.

The legacy `wheel_modules/toggle_drives` remains implemented for service
compatibility; it is not the PAIL B2 behavior. Driver initialization and disable
services under `internal/driver` are not customer operating controls.

Accepted service requests are not completed operations. Track transition or
reset fields on `vehicle/mode`. Recovery requires corrected external blockers,
neutral controls when applicable, valid admission evidence and fresh matching
driver results. The current reset deadline is 20 seconds and driver startup
deadline is 15 seconds. Failed recovery retains inhibition and requires another
explicit request. Old motion commands are discarded.

## Current sensor and operator policies

The current profile marks its PAIL mapping verified and sets
`require_neutral_rearm: false`. B2 admission still requires neutral controls.
`require_enable_interlock: false` does not establish a universal
all-mode operator interlock. MANUAL needs valid operator input; the configured
RP2 selector still gates both autonomous modes. Known physical STOP and the
independent safety wiring must be tested on the delivered vehicle.

With Safety Enabled, direct scanner evaluation-path data must be fresh and
valid. Warning fields impose a speed cap of at most 0.3 m/s; protective fields
inhibit motion. Safety Disabled permits only restricted MANUAL software scanner
bypass at the reduced speed. Stale or invalid selector input cannot grant that
bypass. LaserScan alone does not establish protective-field status.

The physical stop and STO circuit operates independently of software scanner
monitoring.

Battery SOC below 20% is a warning, not a drive-enable or motion block. Invalid,
missing or stale battery state, HV disconnection, applicable charging conditions
and battery faults remain blockers. Receiver error-register reports are advisory
under the current profile; invalid or stale input and applicable STOP/link checks
remain separate conditions. Review these settings explicitly at handover.

## Visualization and limitations

`tf` and `tf_static` are namespaced. Use the RViz command in
[the command reference](commands.md#rviz-visualization) to set the
namespace and TF remappings. Do not add another `robot_state_publisher` for the
same robot. Odometry is wheel-derived local estimation; it is not a map-based
localization system or proof of actual zero movement.

ROS monitoring is not safety-rated. Message checks, a healthy Docker state and
software watchdogs do not prove hardware stop performance. Validate installed
units, direction, braking, field assignment, timing and loss/recovery behavior on
the actual machine. See [validation and handover](software_readiness.md).

## Further information

- [Software architecture](software_architecture.md)
- [Robot configuration](robot_configuration.md)
- [Command reference](commands.md)
- [Operating manual](customer_manual.md)
- [Documentation index](README.md)
