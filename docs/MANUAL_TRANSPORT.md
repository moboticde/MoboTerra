# Manual transport on Raspberry Pi 4

This separate profile retains PAIL manual operation, normal and crab steering,
the original ROMB solver, the paced CAN sender and the miControl drive driver.
Both body translation and the final wheel-contact commands are capped at **0.3 m/s**.
Boost does not raise that ceiling. Steering angle and wheel velocity feedback,
controller status/fault reads, command expiry, STOP, neutral controls and explicit
B2 recovery remain active. Steering alignment still waits for measured angles.

The profile does not launch the supervisor, Vanguard battery node, scanners,
platform diagnostics, odometry, TF or RViz. Laser-free motion requires a fresh
physical RP2 safety-disable selection from the commissioned PAIL mapping.
Leaving RP2, losing the operator, missing required drive feedback or asserting
STOP revokes motion; recovery requires neutral controls and a new B2 press.
Use the platform's independent hardware STOP and a clear controlled transport area.

Only traction **position** reads (SDO 0x3762 on traction nodes) are removed.
Traction speed, drive state, mode and faults remain measured. Public traction
positions are NaN (unmeasured), while steering angles remain real measurements.
The ROMB velocity model receives an unused zero rotation placeholder internally;
this profile cannot provide wheel odometry or traction position continuity.

## Native installation without a Pi build

Download the ARM64 archive and SHA256SUMS from the `manual-arm64-<commit>` GitHub
prerelease, then verify the archive with `sha256sum --check SHA256SUMS` and extract
it in your home directory. The host must already have the ROS 2 Jazzy runtime
dependencies, as on the current MoboTerra Pi native installation.

Stop the existing stack first. In the extracted directory, run:

```bash
bash ./install-native.sh "$HOME/MoboTerra/runtime/platform.yaml"
source ./runtime/native-ros-env.sh
python3 ./checks/manual_transport_smoke.py
```

The last command operates virtual drives only on a separate ROS domain. It checks
normal/crab commands, the speed ceiling, unknown traction positions, STOP/rearm
and RP2 loss. It never uses the physical CAN adapter.

Before a physical launch, keep the platform stationary, controls neutral and B2
released. Prepare the host adapter with the existing MoboTerra host tooling:

```bash
sudo python3 "$HOME/MoboTerra/deploy/current_stack.py" prepare-can \
  --profile "$HOME/MoboTerra/runtime/platform.yaml"
bash ./scripts/start_manual_transport
```

Select RP2 and explicitly press B2 to recover/enable. Do the first drive check
in a clear controlled area with the independent STOP available. Ctrl+C uses the
existing shutdown guard to stop and verify drive disable.

Nothing is installed over `/opt/moboterra`, and no boot service is enabled.
Stop this launch before switching back to the existing full-stack launcher.
Diagnostic terminals must source this archive's `runtime/native-ros-env.sh`
so all participants use the same local DDS settings.

The Docker image contains the same tested ARM64 overlay and defaults to this
manual profile. Its label is `com.mobotic.stack=manual-transport-v1` so the full
stack deployment tool will not silently accept it as a full supervisor image.
The existing fleet images and default supervised launch remain separate.
