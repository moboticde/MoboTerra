# MoboTerra – Raspberry Pi 4 light version

This folder documents the separate Raspberry Pi 4 ARM64 control runtime published on 27 November 2026. It is not the full MoboTerra 2 release on main.

## Release identification

| Item | Value |
| --- | --- |
| Source branch | [pi4-light](https://github.com/moboticde/MoboTerra/tree/pi4-light) |
| Documented source commit | [d7f9b3a](https://github.com/moboticde/MoboTerra/commit/d7f9b3abd98e0b4013e2b21fdd2bbadd69b133f6) |
| Published release | [light-arm64-d7f9b3a](https://github.com/moboticde/MoboTerra/releases/tag/light-arm64-d7f9b3abd98e0b4013e2b21fdd2bbadd69b133f6) |
| Architecture | Native Linux ARM64 |
| Host OS | 64-bit Ubuntu 24.04 |
| ROS | ROS 2 Jazzy |
| Docker profile | light |
| Default ROS namespace | /moboterra |
| Supplied ROS domain | 42 (configurable) |

GitHub Actions completed successfully for this release. The published workflow builds and tests the native ARM64 workspace, checks the light image and runs virtual feedback validation with two CPUs and 2 GiB of memory. This is not a measurement of Pi 4 resource usage or a physical acceptance result. The exact image and commit installed during the earlier physical test must be confirmed against the original test record or the running Pi before claiming that this is the physically tested image.

## Which version to use

| Function | Raspberry Pi 4 light | Full MoboTerra 2 on main |
| --- | --- | --- |
| Four-module miControl driver | Yes | Yes |
| Native ROMB kinematics | Yes | Yes |
| Manual and supervised external control | Yes | Yes |
| Battery and scanner monitoring | Yes | Yes |
| Measured body velocity and joint feedback | Yes | Yes |
| Wheel odometry | No | Yes |
| Robot description and robot state publisher | No | Yes |
| TF publishers | No | Yes |
| Bundled RViz | No | Yes |

The light image intentionally removes visualization and pose-estimation packages to reduce resource demand. No robot navigation or planning is included. An external application requiring pose or transforms must supply its own appropriate estimation and transforms, or use a separately validated full deployment.

## Documentation

- [Installation on Raspberry Pi 4](installation.md)
- [Operation, configuration and ROS interfaces](operation.md)
- [Full MoboTerra 2 documentation](../README.md) (different release; do not copy its defaults or image into this version)

## Software structure

The control path remains the supervised four-module architecture:

```mermaid
flowchart TD
    O["PAIL radio"] --> S["Supervisor"]
    A["External application"] --> S
    S -->|vehicle/cmd_vel| K["Native ROMB + adapter"]
    K -->|kinematics/joint_setpoints| S
    S -->|wheel_modules/command| D["miControl driver"]
    D <-->|Shared CAN0| W["4 wheel modules / 8 drives"]
    D -->|joint_states| K
    K -->|vehicle/measured_velocity| A
    D -->|wheel_modules/status| S
    B["Battery monitor"] --> S
    C["Scanner field status"] --> S
    S -->|vehicle/mode| A
```

KINEMATICOFF candidates pass through the supervisor without inverse kinematics. All final motion and management commands remain owned by the supervisor. The independent physical STOP and STO circuit is outside this software path.

The scanner executable and libraries remain in the image; its Debian package is repackaged to exclude optional demo GUI dependencies. The virtual test uses eight controller protocol models sharing a single CAN publisher/subscriber pair. Physical CAN pacing and freshness requirements are unchanged by this optimization.

Sources: [original Pi4 release guide](https://github.com/moboticde/MoboTerra/blob/d7f9b3abd98e0b4013e2b21fdd2bbadd69b133f6/docs/pi4-light.md), [light Dockerfile](https://github.com/moboticde/MoboTerra/blob/d7f9b3abd98e0b4013e2b21fdd2bbadd69b133f6/deploy/Dockerfile.light), [runtime validation workflow](https://github.com/moboticde/MoboTerra/blob/d7f9b3abd98e0b4013e2b21fdd2bbadd69b133f6/.github/workflows/moboterra-light-arm64.yml).
