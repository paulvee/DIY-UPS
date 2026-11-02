# DIY UPS Controller

DIY UPS project aimed primarily at Raspberry Pi models. This repository currently contains the controller firmware, targeting the ESP32-C3-MINI.

## Target

- Application: UPS for Raspberry Pi models 1 through 5
- Controller: ESP32-C3-MINI-V1
- Development environment: PlatformIO with the Arduino framework
- Current board profile: `esp32-c3-devkitm-1`, provisional until the exact board is checked
- GPIO assignments and flash size: to be verified on the hardware
- Wi-Fi and Bluetooth are not needed and should remain disabled

## Signals

| Signal | Direction | Polarity and meaning |
| --- | --- | --- |
| `3V3_sense` | Input | Active-low; low indicates the Pi's 3.3 V rail is down and its shutdown is complete. |
| `Request_shutdown` | Output | Active-high; assert high to request Pi shutdown and hold high throughout shutdown. Clear low before the next Buck enable. Initialize low. |
| `PWR_Good` | Input | Active-high; high means 12 V is available, low means main power is lost. |
| `EN` | Output | Active-high; high enables the buck regulator, low disables it. |
| `Status` | Output | Active-high LED drive. |

GPIO numbers and electrical interface details are not assigned yet.

## State Machine

### Power-up

At cold startup, sample `3V3_sense` and initialize `Request_shutdown` low. Wait for `PWR_Good` to be high; then set `EN` high and enter Idle. On cold-start completion, flash Status three times, 1 second on and 1 second off.

### Idle

Monitor `PWR_Good`. When it goes low, enter Grace. Flash Status for 0.5 seconds once every 5 seconds.

### Grace

Start a 3-minute timer. If `PWR_Good` returns high, cancel/reset the timer and return to Idle. If the timer expires, set `Request_shutdown` high and enter ShutDown. Flash Status for 0.5 seconds once every 2 seconds.

### ShutDown

Start a 4-minute watchdog timer and record if `PWR_Good` returns high during this state. Keep `Request_shutdown` high; it is a command, not a feedback signal. Detect shutdown completion when `3V3_sense` goes low. On a device without a PMIC, use a separate pulled-up GPIO that is dropped low at shutdown completion. When completion is detected, set `EN` low and enter Power-up. If the watchdog expires first, also set `EN` low and enter Power-up.

While the buck regulator is enabled, flash Status 0.5 seconds on and 0.5 seconds off. Keep the LED off while the buck regulator is disabled.

### Power-up after ShutDown

If `PWR_Good` returned during ShutDown, wait at least 300 ms after disabling the buck, clear `Request_shutdown` low, then set `EN` high and enter Idle so the Pi sees a definite power interruption. If power did not return during ShutDown, remain here until `PWR_Good` is high, clear `Request_shutdown` low, then enable the buck and enter Idle. While waiting, flash Status 0.5 seconds on and 0.5 seconds off.

## Open Details

- Confirm the actual board, flash size, GPIO mapping, and electrical interfaces when the hardware is available.

## Development

From the project directory:

```sh
pio run
pio run -t upload
pio device monitor
```
