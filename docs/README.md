# MoboTerra 2 documentation

This documentation describes the four-wheel-module MoboTerra 2 software baseline of 3 December 2026 ([source commit a59d6d7](https://github.com/moboticde/MoboTerra/commit/a59d6d78e356a57f831a92619f5cab9812c4b1bc)).

MoboTerra runs ROS 2 Jazzy inside Docker on Ubuntu 24.04. It supports radio control and supervised commands from an external application. It does not include autonomous navigation or a safety-rated controller.

## Select the software version

This index describes the full MoboTerra 2 software. For the separate native ARM64 light image published for Raspberry Pi 4 on 27 November 2026, see [Raspberry Pi 4 light documentation](raspberry-pi4/README.md). The Pi4 version has its own source revision, configuration and interface limitations; do not mix the two deployments.

## Start here

| I want to... | Read |
| --- | --- |
| Operate the robot | [Customer operating manual](customer_manual.md) ([Word edition, 20 November](../MoboTerra_user_manual.docx)) |
| Install the software on a new PC | [Installation guide](docker-autostart.md) |
| Start, stop or inspect the robot | [Command reference](commands.md) |
| Understand the software and ROS nodes | [Software architecture](software_architecture.md) |
| Change robot parameters | [Robot configuration](robot_configuration.md) |
| Find hardware assignments | [Four-module configuration](four_module_setup.md) |
| Connect an external ROS application | [ROS interface reference](ros_interface_manual.md) |
| Diagnose and recover from problems | [Troubleshooting](troubleshooting.md) |
| Understand drive startup and B2 recovery | [Drive startup and B2 recovery](drive_startup.md) |

## Engineering references

| Document | Purpose |
| --- | --- |
| [Controller object mapping](controller_object_mapping.md) | miControl communication and units |
| [Control path and latency](control_path_and_latency.md) | Command and feedback timing |
| [Supervisor interfaces](supervisor_interfaces.md) | Control ownership and mode behavior |
| [Native environment](pi-settings.md) | Optional native engineering tools |
| [Fleet updates](fleet-docker-updates.md) | Managed release distribution |
| [Software readiness](software_readiness.md) | Machine-specific engineering acceptance |
| [Hardware monitoring](hardware_monitoring.md) | Engineering commissioning and diagnostics |
| [PAIL commissioning](remdevice_commissioning.md) | Receiver setup and retained historical records |
| [Historical image snapshot](archive/MOBOTERRA_2_SNAPSHOT.md) | 2 December image and archive record, not the later stable image |

Use the current customer and configuration guides for normal operation. Historical examples may describe different hardware, CAN settings or deployment procedures.

## Important

A running Docker container does not establish that the robot is ready to move. Check vehicle readiness and the physical machine. Independent emergency-stop and STO functions must remain effective.

Machine-specific settings and physical acceptance results must be verified on the delivered robot.
