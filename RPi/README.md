# DIY UPS Pi M1

This README is copied from the original project as a starting point. Its
implementation details describe the original project and need to be updated
for the new approach.

Python software for the Raspberry Pi powered by the DIY UPS.

## Project goal

The program is a small, continuously running service that monitors a GPIO input
connected to the UPS or another shutdown-control circuit. When the configured
activation condition is detected, it:

1. Runs an application-defined shutdown procedure.
2. Waits for that procedure to finish successfully or reach a configured
   timeout.
3. Sends the Linux power-off request to shut down the Raspberry Pi.

The shutdown procedure is the integration point for actions such as stopping
services, saving data, sending notifications, and recording events in logs.
It should not include the final power-off request.

The program uses GPIO Zero to monitor a shutdown-request input. At the final
power-off stage, a systemd shutdown hook asserts a separate GPIO output as an
acknowledgment to the UPS.

## Service behavior

- Start automatically at boot under `systemd`.
- Run as a single, continuously running service.
- Restart on failure through `systemd`; do not restart after a successful
  shutdown request.
- Use one service instance for one configured GPIO input.
- Open only the configured shutdown input and optional indicator pins. The
  operator must select pins not needed by another device or service.
- Monitor the configured activation level continuously; the ESP32-C3 mini UPS
  controller presents shutdown requests as a digital level rather than a pulse
  or edge.
- Poll the level and require it to remain active for the configured debounce
  interval (default 0.3 seconds).
- Log startup, GPIO configuration, activation, shutdown progress, and failures.
- Record a shutdown request only once, even if the input remains active.
- Stop cleanly if `systemd` sends a termination signal.

The implementation should not reboot or power off the Pi in response to a
startup failure, a missing configuration, or an unrelated GPIO error.

## GPIO interface

GPIO numbers in this project use the Raspberry Pi Broadcom (BCM) numbering
scheme, not physical header pin numbers.

| Use | Default BCM GPIO | Header pin |
| --- | --- | --- |
| Shutdown request input | GPIO 4 | Pin 7 |
| Shutdown acknowledgment output | GPIO 17 | Pin 11 |

BCM numbering is used in configuration and code. The shutdown request is
active-low by default and is monitored with a pull-up and debounce. GPIO 17 is
driven low while the daemon runs; the late systemd hook attempts to drive it
high for poweroff or halt. On a Pi Model 1, a test showed a 75 ms high pulse,
followed by a low voltage while the 3V3 rail remained on. A reversed-polarity
test went low shortly after the shutdown request, before the final hook. The
positive pulse's timing and reliability still need testing; do not rely on it
to cut power. The hook runs at a late shutdown stage, not after power has been
removed.

Keep the ESP32 disconnected until the GPIO17 signal and its timing are
verified. Any future connection must use a 3.3V-compatible input, common
ground, and suitable protection; do not allow the ESP32 to drive this line or
back-power the Pi after its 3V3 rail falls. Confirm the actual UPS circuitry
and resistor values before connecting. Check that GPIO4 is not claimed by
another peripheral or device-tree overlay.

### Initial measurements

On a Raspberry Pi Model B Rev 2 running Raspberry Pi OS Trixie, with the
shutdown monitor stopped and the UPS disconnected, GPIO4 (P1 pin 7) measured:

- Approximately 3.3 V relative to GND with no test resistor connected.
- A few millivolts when connected to GND through 1 kΩ.
- Approximately 0.5 V when connected to GND through 10 kΩ.

For comparison, GPIO2 (P1 pin 3), which has a 1.8 kΩ pull-up, measured
approximately 1.2 V when connected to GND through 1 kΩ.

After a subsequent boot, GPIO4 measured low with no test resistor connected.
Starting the monitor configured its pull-up and GPIO4 then measured high. The
cause of the earlier high reading with the monitor stopped has not been
verified. GPIO startup configuration can differ between boots, boards, and
software setups.

These measurements help inform the UPS series-resistor choice, but the
complete circuit and input voltage margins must be verified on each target
before relying on shutdown detection.

## Shutdown procedure

Before power-off, the service can run an optional user-configured external
program or script. It runs synchronously, without a shell or arguments, and has
a configurable timeout. Leave `DIY_UPS_PREPARE_COMMAND` unset to skip the
preparation command. Makers who prefer Python can replace or extend the
`run_preparation` function in `src/diy_ups_pi/service.py`.

A typical sequence is:

1. Receive and debounce the GPIO activation.
2. Enter a shutdown-request state and prevent duplicate handling.
3. Stop or prepare application services as required.
4. Save pending data and flush storage.
5. Send notifications and write shutdown logs.
6. Verify that the procedure is complete or that the configured timeout has
   expired.
7. Request a system power-off through the operating system.
8. In systemd's final power-off/halt hook, attempt to drive GPIO17 high.

If the preparation program exits unsuccessfully, cannot be started, or reaches
its timeout, the service logs the failure and continues with the power-off
request. This default favors completing the shutdown before the UPS watchdog
cuts power.

After the preparation procedure completes or times out, the service requests
power-off with `systemctl poweroff`. The service must run as root under
`systemd` so it can request power-off. The final shutdown hook attempts to
drive GPIO17 high; the behavior and timing of the resulting pulse still need
testing. If the Request-Shutdown level is already active when the service
starts, it is handled after the debounce interval.

For the initial bench test, `dry_run_poweroff = true` prints the power-off
command instead of executing it. The preparation command still runs, and the
daemon exits after printing, so restart the service before another trigger.
Set `dry_run_poweroff = false` only when ready to test actual system power-off.

The UPS hardware watchdog is responsible for terminating power if the expected
3V3-rail loss is not detected within its deadline. The Pi service does not need
to implement this watchdog or its power-cut timeout; its responsibility is to
complete shutdown preparation, request operating-system power-off, and assert
the final-stage acknowledgment. Any service timeout applies to the preparation
procedure, not to the UPS watchdog.

## Compatibility targets

GPIO Zero chooses an available GPIO backend. Install a backend supported by the
target OS (for example, `lgpio` on recent Raspberry Pi OS or `RPi.GPIO` on
older releases). The supported Raspberry Pi OS and Python version matrix still
needs to be established through testing.

## Development setup

Open this folder in VS Code and select the Python interpreter in `.venv` if it
is not selected automatically. To recreate the virtual environment:

```sh
python3 -m venv .venv
```

Install the package and run the hardware-free tests:

```sh
.venv/bin/pip install -e .
PYTHONPATH=src .venv/bin/python -m unittest discover -s tests -v
```

## Install as a system service

The installer deploys the daemon, systemd unit, and shutdown acknowledgment
hook from their separate source files. It installs the default configuration
and preparation script only when those files do not already exist, so
re-running it preserves your customizations. On the Pi, install a GPIO Zero
backend supported by that OS, then run the installer from the project directory:

```sh
sudo sh Install-ups.sh
```

The source files are `src/ups-daemon.py`, `deploy/ups-daemon.service`,
`deploy/ups-ack`, `config/ups-daemon.conf`, and
`config/ups-pre-shutdown.sh`. Review `/etc/ups-daemon.conf` and customize
`/etc/ups-pre-shutdown.sh` to match your wiring and shutdown procedure before
relying on the service. The unit runs as root and restarts if the monitor exits
unexpectedly. When upgrading an existing installation, change
`request_pin = 17` to `request_pin = 4` in `/etc/ups-daemon.conf`; the installer
preserves existing configuration files.

## Transfer files from Linux Mint

From the repository folder on Linux Mint, transfer the `RPi` directory to the
Pi's home directory with:

```sh
sh RPi/Transfer-ups.sh
```

Enter the Pi's IP address or hostname and username when prompted. SSH will
request the password if needed; the script does not store it. The first
connection may also ask you to verify the Pi's host key. Existing files in
`~/RPi` with matching names will be overwritten.

This only copies the files; it does not install or start the service. After
connecting to the Pi over SSH, run the installer separately when ready:

```sh
cd ~/RPi
sudo sh Install-ups.sh
```
