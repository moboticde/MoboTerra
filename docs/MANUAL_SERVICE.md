# Manual stack boot and USB CAN recovery

This host-only update manages the already installed native ARM64 manual release
`4f57a8ec0f44e03e29bb1ba25805b27d4f635b98`. It does not rebuild or replace ROS
binaries, change kinematics, increase the 0.3 m/s ceiling or add ROS nodes.

Stop the terminal-launched stack with Ctrl+C before installation. With the robot
stationary, run from the extracted service update:

```bash
sudo bash ./install-service.sh \
  "$HOME/moboterra-manual/moboterra-manual-arm64-4f57a8ec0f44e03e29bb1ba25805b27d4f635b98"
```

The installer disables the old full-stack Docker/legacy boot services, installs
`moboterra-manual.service`, enables it at boot and starts it in the background.
No Ethernet, Wi-Fi, scanner or battery configuration is changed. The service
runs the ROS stack as the normal robot user; only CAN preparation runs as root.

At boot it waits for the configured CAN interface. Once present it brings the
link down, reapplies its configured bitrate (500 kbit/s on this robot), disables
listen-only and automatic bus-off restart, and brings it up. It verifies every
drive is disabled before launching the existing manual program. RP2, neutral
controls and a new explicit B2 enable are required after each startup/recovery.

Unplugging the adapter, changing its ifindex even with the same can0 name, link
down, bus-off, a persistent error-passive/warning state, launch exit or missing
required processes stops the old stack and retries a fresh disabled startup.
Missing hardware or powered-off controllers keep it retrying; an interface
reporting ERROR-ACTIVE alone is not sufficient drive readiness evidence.

The existing guarded shutdown gets time to finish. systemd then owns cleanup of
all remaining child processes, including those in separate process sessions,
before the next CAN reconfiguration. A post-stop attempt verifies drive disable
when CAN is available. USB removal cannot transmit a stop through a missing
connection: the platform's hardware STOP and controller watchdog remain necessary.

The existing configured interface name wins. If that name is absent and exactly
one physical CAN interface exists, it is renamed to the configured name while
the stack is stopped. Ambiguous replacement interfaces are not guessed. To pin
a specific USB adapter when more than one exists, supply its serial as the
installer's second argument. Omit the serial to allow replacement adapters:

```bash
sudo bash ./install-service.sh /absolute/path/to/manual-runtime USB_SERIAL
```

PEAK, gs_usb/candleLight and other kernel SocketCAN adapters use the same path;
the helper never unloads global USB driver modules or power-cycles USB hubs.

```bash
sudo systemctl status moboterra-manual.service --no-pager
sudo journalctl -u moboterra-manual.service -f
sudo systemctl restart moboterra-manual.service
sudo systemctl stop moboterra-manual.service
sudo systemctl disable --now moboterra-manual.service
```

An explicit `systemctl stop` remains stopped until a start or reboot. Disabling
the unit also prevents boot startup. Do not separately run the terminal launcher
while this service is enabled/running; the native lock prevents concurrent use.

CI tests real systemd boot enablement, user/root separation, USB loss/reappearance,
same-name re-enumeration, launch failure and cleanup of an intentionally orphaned
child using simulated CAN data on an ARM64 runner. It sends no physical CAN
commands. Validate real USB reconnect once on the stationary robot before use.
