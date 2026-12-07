# MoboTerra 2 – installation on a new PC

Applies to the stable software baseline of 3 December 2026 ([a59d6d7](https://github.com/moboticde/MoboTerra/commit/a59d6d78e356a57f831a92619f5cab9812c4b1bc)).

This guide explains how to prepare an Ubuntu PC, install the MoboTerra software and connect it to the robot. Run the commands on the Ubuntu PC, not on Windows.

## 1. Prepare the computer

| Requirement | Description |
| --- | --- |
| Operating system | Ubuntu 24.04, 64-bit |
| Processor | AMD64 or ARM64 |
| Network | Wired Ethernet port for the robot |
| CAN | Linux SocketCAN-compatible adapter |
| Permissions | Administrator (sudo) access |
| Internet | Needed to install missing host packages |
| Installation files | Approved MoboTerra project and, if supplied, matching Docker image archive |

Open Terminal (Ctrl+Alt+T on Ubuntu Desktop). Check the operating system and processor:

```bash
cat /etc/os-release
uname -m
```

Ubuntu must be version 24.04. A result of `x86_64` means AMD64; `aarch64` means ARM64. Use the image for that architecture.

You do not need to install ROS 2, RViz or ROMB separately. The installer prepares Docker Engine and the required host utilities; ROS 2 Jazzy, native ROMB, the robot software and RViz run inside the Docker image.

## 2. Copy the software to the PC

Copy the complete approved project to a permanent local folder. The examples below use `~/MoboTerra-main`. If you use another folder, replace that path in the commands.

Do not copy the generated `runtime/` directory or logs from another PC.

If a Docker image archive is supplied, keep it and its checksum beside the project:

```text
Home directory/
  MoboTerra-main/
    install.sh
    src/
    config/
    deploy/
    scripts/
    docs/
  moboterra-amd64.tar
  moboterra-amd64.tar.sha256
```

The archive names here are examples. Use the actual files delivered with the approved release.

Keep the project folder in place after installation: the system service uses its configuration and deployment files.

## 3. Install the software

Keep the robot disconnected during installation on a new PC. Stop any previous robot stack before installing on a replacement or existing PC.

Choose one method:

| Method | When to use it |
| --- | --- |
| A – supplied Docker image | Recommended when Mobotic supplies a validated image for this release and PC architecture |
| B – build from source | Use when only the approved project is supplied |

### Method A – install a supplied Docker image

Use the matching source folder, image archive, checksum and image tag supplied by Mobotic. In this example the archive is in the home directory and is named `moboterra-amd64.tar`.

First verify the archive:

```bash
cd ~
sha256sum -c moboterra-amd64.tar.sha256
```

Continue only if the archive reports `OK`. If verification fails, obtain an intact archive and checksum.

Replace `RELEASE_TAG` with the exact supplied tag, then install:

```bash
cd ~/MoboTerra-main
bash ./install.sh --no-start --image moboterra-current:RELEASE_TAG \
  --image-archive ../moboterra-amd64.tar
```

The installer loads and checks the supplied image. It also installs any missing host prerequisites.

### Method B – build from source

From the approved project folder, run:

```bash
cd ~/MoboTerra-main
bash ./install.sh --no-start
```

The installer requests the administrator password if needed. It installs missing Docker and host tools, builds the image for the PC architecture and runs the software and virtual-stack checks.

A failed build or image check does not publish a new service or control command. Review the error before continuing.

### Check the installation

Both methods above install the service with automatic startup disabled and leave the robot software stopped.

```bash
systemctl show moboterra-current-stack.service \
  -p LoadState -p ActiveState -p UnitFileState
```

Expected result:

```text
LoadState=loaded
ActiveState=inactive
UnitFileState=disabled
```

Validate the installed configuration without starting the robot:

```bash
sudo moboterra-ctl check
```

This uses an isolated container without physical networking or CAN. Successful software checks do not prove physical robot readiness.

## 4. Configure the robot Ethernet connection

Connect the dedicated wired Ethernet link with the robot secured and under qualified service supervision.

The front-left scanner uses address `.5` and the rear-right scanner uses `.6` on the robot's subnet. The PC must use a free address on that same subnet.

| Robot network | Example PC address | Front-left scanner | Rear-right scanner |
| --- | --- | --- | --- |
| 192.168.1.0/24 | 192.168.1.200 | 192.168.1.5 | 192.168.1.6 |
| 192.168.2.0/24 | 192.168.2.199 | 192.168.2.5 | 192.168.2.6 |
| 192.168.3.0/24 | 192.168.3.200 | 192.168.3.5 | 192.168.3.6 |

These are examples, not mandatory PC addresses. Confirm the robot's actual scanner subnet and an unused host address before configuring the PC.

In Ubuntu Desktop:

1. Open Settings → Network.
2. Select the wired connection for the robot and open its settings.
3. In IPv4, choose Manual.
4. Enter the selected IP address and netmask `255.255.255.0`.
5. Leave Gateway empty for a dedicated robot link.
6. Apply the settings and reconnect the wired connection.
7. Configure the connection to activate automatically and be available before desktop login.

Check the result:

```bash
ip -br link
ip -br -4 addr
```

The connected wired interface should show the selected IP address with `/24`. Wi-Fi does not satisfy the robot startup check.

Startup detects a single eligible `192.168.x.x` address on connected physical Ethernet and selects both scanner addresses on that subnet. Addresses ending in .0, .5, .6 or .255 are reserved by the startup check. If several eligible addresses exist, see [Selecting a specific Ethernet address](#selecting-a-specific-ethernet-address).

## 5. Connect and check CAN

Connect the robot CAN adapter. Check that Ubuntu recognizes the configured interface:

```bash
ip -details link show dev can0
```

The supplied configuration uses a single shared `can0` link at 500 kbit/s for the eight drives, PAIL receiver and both battery packs. No separate battery CAN adapter is required.

The service configures this link automatically on startup. It must support normal transmission, not listen-only operation. If `can0` is missing, check the adapter and its Linux driver before starting the software.

## 6. Start the software for the first time

A qualified technician must confirm the hardware connections and independent stopping functions before starting. Secure the robot, keep radio controls neutral and the steering sweep clear.

```bash
sudo moboterra-ctl start
sudo moboterra-ctl status
```

The service prepares CAN and Ethernet, then launches the ROS nodes inside Docker.

The status command shows the service and container state, vehicle mode, motion permission, alerts and both batteries. Use the verbose option for full service information and image identity:

```bash
sudo moboterra-ctl status --verbose
```

Starting the software does not enable the drives. A new B2 request and applicable readiness conditions are required. Follow the [operating manual](customer_manual.md#4-manual-driving) for normal operation after the machine has been checked.

A healthy container does not establish that the robot is ready to drive. See [software readiness](software_readiness.md) for engineering checks on the physical machine.

## 7. Enable automatic startup

After the installation and machine checks are complete, enable startup at the next boot:

```bash
sudo moboterra-ctl enable
```

This enables automatic startup without starting a stopped stack immediately.

| Task | Command |
| --- | --- |
| Start software | `sudo moboterra-ctl start` |
| Stop software | `sudo moboterra-ctl stop` |
| Check status | `sudo moboterra-ctl status` |
| Disable automatic startup and stop now | `sudo moboterra-ctl disable --now` |

Automatic startup does not automatically enable drives. Run only one robot control stack.

## 8. Troubleshoot installation or startup

| Problem | First action |
| --- | --- |
| Installer fails | Read the terminal error; check internet, available disk space and the approved release |
| Image checksum fails | Obtain an intact matching archive and checksum |
| No robot address on connected wired Ethernet | Check cable, interface status and static IPv4 settings |
| Several eligible wired addresses | Select the robot-facing address as described below |
| CAN interface missing | Check the physical adapter and Linux driver |
| Service fails before ROS starts | Read the host service log |
| Service runs but robot is not ready | Inspect vehicle status and follow the reported reason |

Useful diagnostic commands:

```bash
sudo moboterra-ctl logs --host --lines 100
sudo moboterra-ctl logs --lines 200
sudo moboterra-ctl can
sudo moboterra-ctl status
```

For ongoing ROS output, use `sudo moboterra-ctl logs --follow`. Ctrl+C exits the log display without stopping the software.

## Installation options

All options apply to `bash ./install.sh`. The wrapper `bash deploy/install.sh` calls the same installer.

| Option | Result |
| --- | --- |
| No option | Build/check image, install CLI/service, enable startup at next boot; leave stopped now |
| `--no-start` | Install CLI/service with boot startup disabled; leave stopped |
| `--start` | Enable boot startup and start ROS after successful installation |
| `--software-only` | Build/check image and install CLI without registering the robot service or loading CAN modules |
| `--image IMAGE` | Select a prepared image, pull if absent, validate and pin its image ID |
| `--image-archive FILE` | Load an archive and select its image with `--image` |
| `--ros-domain-id ID` | Set ROS domain (0–232); preserves the project setting if omitted (43 in the supplied source) |
| `--owner USER` | Optional service-personnel override of the runtime user identity |

On an existing installation, `--software-only` preserves the selected deployment image and ROS domain. Use a full stopped-stack installation to select an update.

## Install the same release on multiple PCs

For a prepared image, build and validate once per processor architecture. Then distribute the same approved project, image tag, archive and checksum to every compatible PC.

On a staging AMD64 PC, for example:

```bash
cd ~/MoboTerra-main
bash ./install.sh --software-only
```

Use the exact tag printed by the successful build, not the example placeholder:

```bash
image=moboterra-current:YOUR_BUILD_TAG
sudo docker image save --output /tmp/moboterra-amd64.tar "$image"
(cd /tmp && sha256sum moboterra-amd64.tar > moboterra-amd64.tar.sha256)
```

Record the source revision, image identity, architecture and checksum. Copy the matching project (excluding `runtime/`) and both archive files to each PC. Follow Method A above.

See also [installation on other PCs](../INSTALL_OTHER_PCS.md).

## Selecting a specific Ethernet address

If startup detects several eligible addresses, select the robot-facing address explicitly. Stop the software before modifying this service setting.

For example, to select `192.168.2.199` for the current boot:

```bash
sudo systemctl edit --runtime --drop-in=robot-host-ip.conf moboterra-current-stack.service
```

Enter the following above the editor's discard marker and save:

```ini
[Service]
Environment=MOBOTERRA_ROBOT_HOST_IP=192.168.2.199
```

The address must already be assigned to connected physical Ethernet. The service uses this address to select the scanner subnet. A runtime override expires on reboot. For a permanent setting, reserve or configure the static address and omit `--runtime`.

## Boot and shutdown behavior

The installed service and container are both named `moboterra-current-stack`.

Systemd waits for Docker and the network. The Ethernet and CAN preflight checks share a 60-second timeout. The service generates `runtime/platform.yaml` for the selected scanner network. Do not edit that generated file.

At startup the current shared CAN profile brings `can0` down, sets 500000 bit/s and brings it up, then validates the link. It does not change listen-only or bus-off restart settings, reset USB hardware or retry hardware recovery. Failures are reported in the host journal.

The installed service has a 300-second startup allowance. Older installations without it may need a service-personnel override (`TimeoutStartSec=300`).

Systemd owns the lifecycle. Docker restart is disabled; an exited stack requires an explicit start. Native and Docker launches share a lock. ROS node respawn and container health do not prove motion readiness.

An orderly stop withdraws command authority and verifies drive disable, with a 45-second container stop allowance. Inspect the result in ROS logs. If disable cannot be verified, use the independent machine stopping procedure. The software is not a substitute for emergency stop or STO.

## Operations and maintenance

Open RViz from the logged-in robot desktop:

```bash
moboterra-ctl rviz
```

The supplied image includes RViz and the robot visualization configuration. Closing RViz does not stop the stack.

Central YAML and `ros.env` changes take effect after a deliberate restart. Source code changes require rebuilding and reinstalling the image. Back up the current approved configuration before making changes.

Use `sudo moboterra-ctl check` to validate settings. Image rollback (`sudo moboterra-ctl rollback`) selects the previous installed image after validation, retains current configuration and leaves ROS stopped. It does not restore source, firmware, calibration or configuration.

For the approved PAIL service restart gesture and conditions, see the [joystick guide](../src/mobotic_manual_control/README.md). Host listener messages are available with `journalctl -u moboterra-joystick-listener.service`.

ROS logs are stored under `runtime/ros/log`. Docker output is limited to five 20 MiB files. Preserve the project at its installed path; relocate it only through a reviewed reinstallation.

## Deployment details for service personnel

The installer uses the official signed Docker Ubuntu package repository on fresh hosts and compatible Ubuntu plugins for existing Ubuntu-packaged Docker. It does not remove existing engines, images, volumes or container data. Unsupported Docker packaging arrangements require a reviewed migration.

The image uses the pinned native ROMB vendor package for the selected architecture (`deploy/vendor/agv_kinematics_arm64.deb` or `deploy/vendor/agv_kinematics.deb`). Package checksum and executable architecture are checked. No QEMU or native host ROS installation is required.

The build runs ROS tests and the original solver test. Installation checks include image identity, runtime integrity, launcher, RViz, isolated virtual feedback, Compose and systemd configuration.

The container runs as a non-root numeric UID/GID with a read-only filesystem, host networking, private IPC and host PID visibility. Fast DDS uses UDPv4 for the managed stack and its RViz launcher. Central YAML and `ros.env` are read-only mounts; runtime data is writable. USB operator devices are not passed through by this deployment.

The old two-adapter deployment and `--romb-runtime` installation option are not used in the stable stack. The installer alias `scripts/install_docker_autostart.sh` remains available.

Further references: [command reference](commands.md), [engineering validation](software_readiness.md), [documentation index](README.md).
