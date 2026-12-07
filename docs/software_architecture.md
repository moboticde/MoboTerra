# MoboTerra 2 – software architecture

Applies to the stable software baseline of 3 December 2026 ([a59d6d7](https://github.com/moboticde/MoboTerra/commit/a59d6d78e356a57f831a92619f5cab9812c4b1bc)).

This guide explains how the software is organized, which ROS 2 nodes run on the robot and how commands and feedback travel through the system. It is intended for service technicians and application integrators.

## 1. Software overview

MoboTerra is a vehicle control platform with four powered wheel modules. It accepts radio commands or commands from an external application. It does not plan routes or provide autonomous navigation.

| Component | Purpose |
| --- | --- |
| Ubuntu 24.04 | Host operating system and hardware interfaces |
| Docker Engine | Runs the supplied MoboTerra software image |
| systemd | Starts and stops the container, including startup at boot |
| ROS 2 Jazzy | Communication between software components |
| MoboTerra nodes | Control, monitoring and diagnostics |
| ROMB | Native kinematics solver for the four wheel modules |
| RViz | Optional visualization of robot state and sensor data |

The installed service is `moboterra-current-stack.service` and the container is `moboterra-current-stack`. Use `moboterra-ctl` to manage the software on the Ubuntu PC. Native host ROS is not required.

## 2. Project folder structure

```text
MoboTerra-main/
  install.sh
  src/
    mobotic_bringup/
    mobotic_config/
    mobotic_description/
    mobotic_driver/
    mobotic_interfaces/
    mobotic_kinematics/
    mobotic_manual_control/
    mobotic_odometry/
    mobotic_safety/
    mobotic_scanner_projection/
    mobotic_supervisor/
    mobotic_vanguard_battery/
  config/
  deploy/
  scripts/
  docs/
  runtime/       (generated during installation and operation)
```

| Folder or file | Purpose |
| --- | --- |
| `install.sh` | Installs and checks the Docker deployment |
| `src/` | ROS 2 packages, including source code and configuration |
| `src/mobotic_config/config/` | Persistent robot geometry, hardware assignments, limits and component settings |
| `config/` | ROS environment, visualization and other deployment settings |
| `deploy/` | Docker build and host service implementation |
| `scripts/` | Launchers and engineering utilities |
| `docs/` | Customer and engineering documentation |
| `runtime/` | Generated deployment files and logs; not the source configuration |

The most important customer configuration file is [platform.yaml](../src/mobotic_config/config/platform.yaml). Do not edit the generated runtime profile or files inside the running container.

## 3. ROS 2 basics

ROS 2 connects independent software components through named interfaces.

| Term | Meaning | Example |
| --- | --- | --- |
| Node | A running software component | `/moboterra/mobotic_supervisor` |
| Topic | A channel for sending and receiving messages | `/moboterra/vehicle/mode` |
| Message | The data structure used on a topic | `mobotic_interfaces/msg/VehicleModeState` |
| Service | A request and response interface | `/moboterra/vehicle/set_mode` |
| Parameter | A setting used by a node | A configured motion limit |
| Namespace | Prefix used to group robot interfaces | `/moboterra` |
| ROS domain | Logical communication group | 43 in the supplied source; configurable |

A ROS package is a collection of code, configuration or message definitions. A package can provide several nodes, or no running nodes at all.

## 4. Main ROS nodes

The following names are relative to the default namespace `/moboterra`. The table describes the normal supervised hardware launch, not a live capture.

### Control and motion

| Node name | ROS package | Responsibility |
| --- | --- | --- |
| `operator` | `mobotic_manual_control` | Processes PAIL radio input and produces operator commands, state and mode requests |
| `mobotic_supervisor` | `mobotic_supervisor` | Selects the command source, evaluates readiness and owns final motion and drive-management commands |
| `romb_kinematics_original` | `mobotic_kinematics` | Runs the original ROMB inverse and direct kinematics |
| `mobotic_kinematics` | `mobotic_kinematics` | Adapts the MoboTerra command and feedback interfaces to ROMB |
| `mobotic_driver` | `mobotic_driver` | Communicates with all eight miControl drives and checks final commands and feedback |
| `mobotic_odometry` | `mobotic_odometry` | Integrates measured body velocity into local wheel odometry |

### Sensors and diagnostics

| Node name | ROS package | Responsibility |
| --- | --- | --- |
| `vanguard_battery_monitor` | `mobotic_vanguard_battery` | Reads both battery packs and reports measurements and system readiness |
| `front_left_scanner` | `sick_safetyscanners2` | Receives front-left scanner data over Ethernet |
| `rear_right_scanner` | `sick_safetyscanners2` | Receives rear-right scanner data over Ethernet |
| `scanner_evaluation_projection` | `mobotic_scanner_projection` | Prepares scanner evaluation data |
| `scanner_safety_adapter` | `mobotic_safety` | Converts scanner evaluation data into monitored field status |
| `platform_diagnostics` | `mobotic_bringup` | Reports component health and diagnostic information |
| `robot_state_publisher` | `robot_state_publisher` | Publishes robot model transforms from joint feedback |

### Communication nodes and optional tools

| Node or group | Responsibility |
| --- | --- |
| `socket_can_sender` | Shared paced CAN transmitter for the current hardware bus |
| SocketCAN receiver (robot namespace) | Receives shared CAN traffic on `can0` |
| SocketCAN receiver (`battery_can` namespace) | Receives filtered battery traffic |
| SocketCAN receiver (`operator_rx` namespace) | Receives radio input frames |
| SocketCAN receiver (`operator_events` namespace) | Receives radio receiver events and status frames |
| RViz (`rviz2`) | Optional viewer; not required for vehicle control |

The CAN receivers are launched through the `ros2_socketcan` package. Although several software receivers are used, they listen to the same physical CAN interface in the supplied profile. Use the live node list to confirm their fully qualified names.

The normal boot launch is supervised, uses the PAIL receiver and starts without RViz. Virtual test nodes, USB joystick input and the separate manual-only test authority are not part of this normal hardware deployment.

Source: [main ROS launch file](../src/mobotic_bringup/launch/moboterra.launch.py), [ROMB launch](../src/mobotic_kinematics/mobotic_kinematics/launching.py), [CAN bridge launch](../src/mobotic_bringup/launch/sdo_socket_can_bridge.launch.py).

## 5. How a motion command reaches the wheels

```mermaid
flowchart TD
    O["Radio operator"] -->|operator/cmd_vel| S["Supervisor"]
    A["External application"] -->|autonomy/cmd_vel| S
    A -->|autonomy/joint_setpoints - mode 2| S
    S -->|vehicle/cmd_vel| K["ROMB and adapter"]
    K -->|kinematics/joint_setpoints| S
    S -->|wheel_modules/command| D["miControl driver"]
    D --> C["CAN bus"]
    C --> W["Four steering and four traction drives"]
```

In MANUAL and AUTONOMOUS modes, the supervisor receives a body-velocity candidate from the selected source. ROMB converts body velocity into individual steering and traction setpoints (inverse kinematics). The supervisor evaluates the returned candidate before issuing final commands to the driver.

In KINEMATICOFF, the external application supplies joint candidates instead of body velocity. Steering position and traction current are commanded through the supervisor without inverse kinematics. Feedback and supervision remain active.

The driver translates final commands into miControl CAN communication. The supervisor also owns drive-management requests, including enable and reset. External applications must not publish to the internal final-command, kinematics or management topics.

For supported modes and exact message formats, see the [ROS interface reference](ros_interface_manual.md).

## 6. How measured feedback reaches the application

```mermaid
flowchart TD
    W["Wheel modules"] -->|CAN feedback| D["miControl driver"]
    D -->|joint_states| K["ROMB and adapter"]
    D -->|wheel_modules/status| S["Supervisor"]
    K -->|vehicle/measured_velocity| O["Wheel odometry"]
    O -->|vehicle/odom| A["External application / RViz"]
    K -->|vehicle/measured_velocity| A
    D -->|joint_states| R["Robot state publisher"]
    R -->|tf and tf_static| A
    S -->|vehicle/mode| A
```

Direct kinematics calculates measured body velocity from actual wheel feedback. The odometry node integrates that velocity into a local estimate of pose and motion.

| Information | Meaning |
| --- | --- |
| `vehicle/cmd_vel` | Internal commanded body velocity |
| `joint_states` | Measured steering and traction joint values |
| `vehicle/measured_velocity` | Body velocity calculated from measured wheel feedback |
| `vehicle/odom` | Local wheel-derived pose and velocity |
| `wheel_modules/status` | Per-module drive status |
| `vehicle/mode` | Effective mode, readiness, permission and fault information |

A command is not a measurement. Wheel odometry is not absolute localization and can accumulate error. A missing measurement is not proof of standstill.

## 7. Hardware communication

The robot PC uses two physical communication paths: CAN for drives, radio and batteries; wired Ethernet for the scanners. The four-module graph below shows the actual source-defined CAN assignments for all eight drives. All four modules are required; this is a source-derived diagram, not a live ROS capture.

```mermaid
flowchart LR
    PC["Robot PC"] <-->|can0 - 500 kbit/s| CAN["Shared CAN bus"]
    CAN --- FL["Front left: steering 1, traction 2"]
    CAN --- FR["Front right: steering 3, traction 4"]
    CAN --- RL["Rear left: steering 7, traction 8"]
    CAN --- RR["Rear right: steering 5, traction 6"]
    CAN --- P["PAIL receiver"]
    CAN --- B["2 battery packs"]
    PC <-->|Wired Ethernet| E["Robot network"]
    E --- F["Front-left scanner - .5"]
    E --- R["Rear-right scanner - .6"]
```

| CAN participant | Supplied assignment |
| --- | --- |
| Front-left steering / traction | 1 / 2 |
| Front-right steering / traction | 3 / 4 |
| Rear-left steering / traction | 7 / 8 |
| Rear-right steering / traction | 5 / 6 |
| PAIL receiver | Node 10 |
| CAN master | Node 11 |
| Battery 1 / Battery 2 | Source addresses 0xF3 / 0xF4 |

The battery monitor only receives data, but the shared physical bus must support transmission. There is no separate battery CAN adapter in the current deployment.

The two scanners use addresses ending in .5 and .6 on the selected robot subnet. The managed service detects the eligible wired host address and generates the scanner profile at startup. See [network setup](docker-autostart.md#4-configure-the-robot-ethernet-connection) and [four-module hardware configuration](four_module_setup.md).

## 8. Readiness and motion supervision

The supervisor evaluates the selected command source, freshness of drive and operator feedback, battery readiness, scanner status and required component health.

```mermaid
flowchart TD
    D["Drive feedback"] --> S["Supervisor"]
    O["Operator state"] --> S
    B["Battery readiness"] --> S
    C["Scanner field status"] --> S
    H["Component health"] --> S
    S --> M["vehicle/mode: readiness, permission and reasons"]
    S --> F["Final motion and drive management"]
```

A running service and healthy container are not sufficient for motion permission. The software starts with the drives disabled. Normal drive enable requires a new B2 request and applicable readiness conditions.

The independent emergency stop and STO circuit is outside the software control path. ROS monitoring and software motion inhibition do not replace the physical stopping functions.

## 9. Inspect the running ROS system

Run the following read-only inspection commands on the Ubuntu robot PC while the current container is running.

```bash
sudo moboterra-ctl status
sudo moboterra-ctl ros node list
sudo moboterra-ctl ros topic list -t
sudo moboterra-ctl ros service list -t
```

Inspect a specific node:

```bash
sudo moboterra-ctl ros node info /moboterra/mobotic_supervisor
```

This shows its publishers, subscribers and services. To inspect a topic and read its latest published status:

```bash
sudo moboterra-ctl ros topic info /moboterra/vehicle/mode
sudo moboterra-ctl ros topic echo --once /moboterra/vehicle/mode
```

To view the running configuration exposed by a node:

```bash
sudo moboterra-ctl ros param list /moboterra/mobotic_supervisor
```

A topic command may wait until data is available. Use Ctrl+C to exit the inspection; this does not stop the robot software.

For visualization, open RViz from the logged-in robot desktop:

```bash
moboterra-ctl rviz
```

RViz does not start a second robot stack and closing it does not stop the vehicle. Do not start another robot state publisher for the same robot.

## Further information

- [Robot configuration](robot_configuration.md)
- [Operating manual](customer_manual.md)
- [Installation on a new PC](docker-autostart.md)
- [ROS interface reference](ros_interface_manual.md)
- [Command reference](commands.md)
- [Documentation index](README.md)
