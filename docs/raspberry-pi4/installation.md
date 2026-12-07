# Install MoboTerra light on Raspberry Pi 4

Use the published ARM64 light image from the [release record](README.md), not the full image built by the current main branch. The Pi runs Ubuntu 24.04 64-bit with Docker; ROS and native ROMB are included in the image.

## 1. Prepare the Pi

Secure the robot and disconnect it for initial installation. Use an appropriate power supply, storage, network connection and supported SocketCAN adapter. Internet access and GitHub/package access are needed for downloading the source, dependencies and image.

```bash
cat /etc/os-release
uname -m
```

Expected: Ubuntu 24.04 and `aarch64`. Do not use a 32-bit OS or AMD64 image.

## 2. Obtain matching source and release information

For a fresh checkout:

```bash
git clone --branch pi4-light https://github.com/moboticde/MoboTerra.git ~/MoboTerra-pi4
cd ~/MoboTerra-pi4
git switch --detach d7f9b3abd98e0b4013e2b21fdd2bbadd69b133f6
git rev-parse HEAD
```

For an existing installation, stop the stack, preserve the current checkout and back up the approved configuration before switching revisions. Keep the installation directory at a permanent location; the installed service and CLI refer to it.

Download [release.json](https://github.com/moboticde/MoboTerra/releases/download/light-arm64-d7f9b3abd98e0b4013e2b21fdd2bbadd69b133f6/release.json) from the [published release](https://github.com/moboticde/MoboTerra/releases/tag/light-arm64-d7f9b3abd98e0b4013e2b21fdd2bbadd69b133f6). Verify that its `commit` is the full commit above, `architecture` is `arm64` and `profile` is `light`. The `image` field identifies the exact digest-pinned container. Use the actual digest from this manifest; the placeholder below is not an image identity.

## 3. Install the light image

From the checkout at the pinned revision, replace the placeholder with the image value from the release manifest:

```bash
IMAGE='ghcr.io/moboticde/moboterra@sha256:IMAGE_DIGEST'
sudo docker pull --platform linux/arm64 "$IMAGE"
bash ./install.sh --no-start --image "$IMAGE"
```

If Docker is not installed yet, omit the explicit pull; the installer prepares missing host prerequisites and pulls the supplied image. If the registry requires authentication, use the authorized Docker credentials for the account running the pull.

Always use `--image` for this release. Running the installer without it builds the normal full Docker target, not the light image. The installer performs isolated validation, registers the service, leaves it stopped and disables boot startup.

```bash
sudo moboterra-ctl check
systemctl show moboterra-current-stack.service -p LoadState -p ActiveState -p UnitFileState
```

Expected service state after installation: loaded, inactive, disabled. Do not start the robot if validation fails.

## 4. Configure the robot connections

The supplied source profile uses one transmitting `can0` interface at 500000 bit/s for all eight miControl drives, the PAIL receiver and both battery packs. Do not use a separate listen-only battery adapter.

Set the robot-facing wired Ethernet port to an approved free IPv4 address on the scanner subnet. The source example is host `192.168.1.200/24`, front-left scanner `192.168.1.5`, rear-right scanner `192.168.1.6`. The managed service detects the eligible connected robot network and generates the runtime scanner profile. Keep the source configuration and the actual hardware assignment consistent.

```bash
ip -br link
ip -br -4 addr
ip -details link show dev can0
```

The service prepares CAN and the scanner network at startup. Verify physical cabling, termination and addressing through the approved machine commissioning procedure.

## 5. Start and check

Only after hardware checks and authorization, with the operating area clear and radio controls neutral:

```bash
sudo moboterra-ctl start
sudo moboterra-ctl status
sudo moboterra-ctl ros topic echo --once /moboterra/vehicle/mode
```

Startup does not enable drives. A new neutral B2 request and applicable readiness are required. See [operation](operation.md).

Enable automatic startup only if required and approved:

```bash
sudo moboterra-ctl enable
```

To stop and disable future boot startup:

```bash
sudo moboterra-ctl disable --now
```

## 6. Updates and recovery

Keep the installed source commit, release manifest, exact image digest and approved YAML together. Before updates, stop the stack and preserve local configuration. Do not update the Pi4 checkout to main as a routine documentation update. A different software/image revision requires validation.

The image rollback command `sudo moboterra-ctl rollback` requires a previous installed image, validates against the current configuration and leaves the stack stopped. It does not restore source, YAML or calibration.

Source: [original Pi4 installation instructions](https://github.com/moboticde/MoboTerra/blob/d7f9b3abd98e0b4013e2b21fdd2bbadd69b133f6/docs/pi4-light.md), [installer](https://github.com/moboticde/MoboTerra/blob/d7f9b3abd98e0b4013e2b21fdd2bbadd69b133f6/deploy/install.sh).
