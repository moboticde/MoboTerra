# MoboTerra2 updatex snapshot (historical)

This is the retained 2 December 2026 image/archive record, not the 3 December stable software baseline described in the [customer documentation](docs/README.md). Do not use the older archive identity or test results as evidence for the later image. Obtain the approved matching image, tag and checksum for the intended release before installation.

Captured from the running `moboterra-current-stack` deployment on December 2, 2026.

| Item | Value |
| --- | --- |
| Platform | `linux/amd64` |
| Build revision label | `e0969af29217` |
| Local Docker tag | `moboterra-current:20261201114742634919` |
| Running Docker image ID | `sha256:d5801e6a8911fb6df82d6c63f929d10179e9a8d1baec802061acb1e7d56e2adc` |
| Local archive | `MoboTerra2-updatex-amd64-d5801e6a.tar.gz` |
| Archive size | 985,074,565 bytes |
| Archive SHA-256 | `c3882a68fadd83afd282f6dbff4e3e8f81a1d50adc95aa428ecfef2acb2059b7` |

This branch records the source used by the local build, including the B2 admission timeout, battery SOC reporting while charging, and the ROS operator interface cleanup. Checksums for installed supervisor, battery monitor, manual control, battery and operator interfaces, and virtual platform code matched the source files in this snapshot.

The archive was exported from the running image. All 30 runtime layers and 35 OCI blobs passed checksum verification. The local archive and its checksum file are in the robot PC's home directory. The deployment generates `runtime/platform.yaml` and mounts it at startup. See the [installation guide](INSTALL_OTHER_PCS.md) for host setup.

## Verification

- 282 source regression tests passed inside a disposable container using this image.
- In AUTONOMOUS mode, a sustained 3.000 m/s forward request produced peak commands of 2.000 m/s with clear scanners and 0.300 m/s with a simulated rear-right yellow warning. Supervisor output and virtual wheel targets agreed in both cases.
- A single 3.000 m/s request produced a 0.125 m/s peak and the supervisor returned the command to zero 0.296 s after publication.

## Restore the local archive

Copy the archive and checksum to an AMD64 Docker host and run:

```bash
sha256sum -c MoboTerra2-updatex-amd64-d5801e6a.tar.gz.sha256
sudo docker image load --input MoboTerra2-updatex-amd64-d5801e6a.tar.gz
```
