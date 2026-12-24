# DIY UPS Controller

DIY UPS project aimed primarily at Raspberry Pi models. This repository contains controller firmware for generic ESP32-C3 modules and the Waveshare ESP32-C3 Zero. The ESP32 WROOM32 environment is retained as a secondary breadboard target.

## Target

- Application: UPS for Raspberry Pi models 1 through 5
- Controller: ESP32-C3-MINI-V1 (160 MHz, 400 KB SRAM, 384 KB ROM, 4 MB stacked flash)
- Development environment: PlatformIO with the Arduino framework
- Default environment: `esp32-c3-devkitm-1` for the PCB's ESP32-C3 Mini, with USB CDC serial enabled and no RGB LED. For the Waveshare ESP32-C3 Zero pin map and RGB LED, select `esp32-c3-waveshare`. The pin map in `src/main.cpp` follows the selected build environment. The legacy `esp32dev` WROOM32 environment is optional.
- I2C and SPI pins are kept free for a possible external ADC if the on-chip ADC proves too inaccurate.
- Wi-Fi and Bluetooth are not needed and are not used.
- The controller manages the power sequence: the buck stays off until the controller enables it. Independently of the firmware, the buck UVLO cuts out at a 6 V cell voltage as an emergency stop, and the charger always works.

## Signals

| Signal | Direction | C3 GPIO | WROOM32 GPIO (test) | Polarity and meaning |
| --- | --- | --- | --- | --- |
| `Shutdown_OK` | Input | 6 | 27 | Active-high shutdown completion pulse from the Pi (75 ms). Rising-edge interrupt; internal pull-down enabled. |
| `Request_shutdown` | Open-drain output / input | 5 | 16 | Active-low; pull low to request Pi shutdown and hold low throughout shutdown. Release before the next buck enable. The controller does not read this line to determine boot completion. |
| `PWR_Good` | Unused | 4 | 26 | The hardware remains fitted, but the firmware does not configure or read this input. The 12 V ADC is used for supply supervision instead. |
| `EN` (`Buck_EN`) | Output | 7 | 25 | Logically active-high enable of the buck. Hardware: the GPIO drives an N-MOSFET (Q13, AO3400A) that pulls the buck EN low, with a 100K pull-up to +5 V, so the GPIO is active-low and a gate pull-up to 3.3 V keeps the buck off while the controller boots. |
| `Status` | Output | 3 | 17 | Active-high drive for the PCB status LED (D11). |
| `Force shutdown` | Input | 21 | - | Active-low push button to ground; uses the ESP32 internal pull-up and a 50 ms software debounce. |
| `RGB LED` | Output | 10 | - | On-board WS2812 of the Waveshare ESP32-C3 Zero, driven with `neopixelWrite`. Same flash pattern as `Status`, with a colour per state: red for Booting and Idle, green for Grace, magenta for ForceShutdown, blue for ShutDown and yellow for Recovery, at low brightness. Enabled only for the Waveshare environment. |
| `ADC` (`V_Bat`) | Input | 0 | 34 | 2S cell voltage through a level-shift front end (Q12, Q14) that maps 5.5 V to 102 mV and 8.6 V to 689 mV. Linear fit of 32 measured points at a 5.00 V supply (R50 = 20K): gain 0.18974, offset 4.973 V. Averaged over 32 samples, with a 1 ms delay per sample. A -0.0947 V calibration offset is currently applied. 0 dB attenuation. No rail-voltage compensation is applied; the separate mains monitor is used for supply supervision. A 1 µF ceramic capacitor at the pin was used in bench testing. |
| `ADC` (`V_Mains`) | Input | 1 | 35 | Measures the 12 V input through a 1.1M upper / 56k lower divider, producing about 0.581 V at 12 V. Readings average 32 samples with a 1 ms delay per sample and use 0 dB attenuation. The input is checked every second in all states; a 1 µF ceramic filter capacitor at the pin was used in bench testing. |

The pin numbers are set in `src/main.cpp`; the C3 numbers are noted in the comments. GPIO2 is a strapping pin on the C3 and is left unused. The PCB uses the generic C3 configuration and its status LED; it does not use the Waveshare RGB LED.

## State Machine

The firmware uses a state machine. The current state is printed once per second. The 12 V input is averaged over 32 ADC samples and checked once per second. Input voltage of at least 10.0 V so the cells can be charged must be observed for 5 seconds before startup, return from Grace, or recovery. A reading below 10.0 V (charging compromised) resets that stability timer.

### Power-up

At cold startup, release `Request_shutdown` and keep the buck off. Wait for the 12 V input to be stable at or above 10.0 V; then enable the buck and enter Booting.

### Booting

When the buck is enabled, keep Pi power on for the fixed `kBootPeriodMs` boot
period (currently 35 seconds). This applies both at initial startup and after a
UPS recovery cycle. During this period, boot progress signals and battery
voltage do not change the state or interrupt power. When the timer expires,
enter Idle if mains power is available; otherwise enter Grace. Low-battery
handling resumes in Grace.

Boot time varies by Pi model, storage, Wi-Fi, and software setup. Measure from
buck enable to completion of boot and application startup across several cold
boots. Set `kBootPeriodMs` longer than the slowest measured time with suitable
safety margin. The current 35-second period for the RPi Model 4b is only a starting point.
Recheck the Grace and shutdown watchdog settings for the same setup before relying on it.
Status flashes for 0.5 seconds, then turns off for 0.5 seconds, repeating once
per second throughout Booting.

### Idle

Monitor the input voltage. A reading below 10.0 V enters Grace; we either lost the 12V due to a loss of the mains, or the 12V supply is compromised and cannot supply enough power; in Grace we decide what to do next. Flash Status for 0.5 seconds once every 5 seconds.

### Grace

If the 12V is gone or is below the cell voltage, we automatically switch to battery power. If the 2S pack voltage is below 7.0 V for 3 consecutive 1-second readings, or the Grace period reaches 5 minutes, pull `Request_shutdown` low and enter ShutDown. Return to Idle once the input has been at or above 10.0 V for 5 seconds; if power becomes stable exactly when the Grace period expires, return to Idle unless low battery has already been confirmed. Cell and input voltages are printed together every second. Flash Status for 0.5 seconds once every 2 seconds.

### ForceShutdown

An active-low press on the GPIO21 force-shutdown input starts a forced shutdown sequence after 50 ms of stable contact. The status LED stays on while the button is held. When the button is released and the release is debounced for 50 ms, the controller enters ShutDown and pulls `Request_shutdown` low. This path is available outside ShutDown and Recovery, including Booting, Idle, Grace, and cold power-up. With `DEBUG_PRINT` enabled, the serial monitor reports the recognized press and release; the periodic state line shows `ForceShutdown` while the state remains active.

### ShutDown

Start a 4-minute watchdog timer. Keep `Request_shutdown` low; it is a command, not a feedback signal. A rising edge on `Shutdown_OK` is latched by an interrupt only while `Request_shutdown` is asserted, so the Pi's 75 ms pulse (Model 1b) can be detected even between controller iterations. The latch is cleared when shutdown is requested. This software gate does not filter noise or verify pulse duration while the request is active. When completion is detected, or the watchdog expires first, disable the buck and enter the Recovery state. While in Shutdown, the battery is printed once per second. If it falls below 6.4V, a warning is printed and the buck is turned off to have enough energy remaining for another cycle. Flash Status 0.5 seconds on and 0.5 seconds off while the battery is at or above 6.4V; keep it on without flashing while the battery is below 6.4V.

The serial monitor reports `Shutdown_OK received` once per shutdown request, including if the signal arrives during Recovery while the request is still asserted.

### Recovery (power-up after ShutDown)

Wait at least 2 seconds after disabling the buck and until the input has been at or above 10.0 V for 5 seconds. Then release `Request_shutdown`, enable the buck, and enter Booting. Power restored during ShutDown counts toward the 5-second stability period, provided it remains available. While waiting for main power to return, flash Status 0.5 seconds on and 0.5 seconds off.

After a button-initiated shutdown, Recovery also waits for a new button press and release before restarting. A press begun before Recovery does not count. If input power is not yet stable, the restart request waits until it is. This forced-off condition is held only in RAM: an ESP32 reset or power cycle clears it and can restart the Pi.

The cells continue to supply voltage to the rest of the circuit, including the ESP. When the HY2120 detects a cell voltage at or below 5.8V, it will disconnect the cells from the rest of the circuit and everything becomes powerless. When the 12V becomes available again, the whole system will go through a power-up sequence and start in Power Up.

## Watchdog

The controller loop is not registered with the ESP32 task watchdog, to avoid a loop-watchdog reboot interrupting power to the Pi. A hung loop is an accepted risk: it may leave the UPS unable to respond to power loss or a low battery. The HY2120 remains the battery-protection backstop, but cannot provide a clean Pi shutdown.

Other reset causes, including the ESP32 framework's interrupt watchdog, can still reboot the controller. The gate pull-up and startup sequence turn the buck off during a reset, interrupting Pi power. This is separate from the ShutDown state timeout described above, which remains enabled.

## Test Configuration

These settings in `src/main.cpp` are for bench testing and must be restored for the real hardware:

- `CAL_ADC` is 1: This is used to determine the ADC measurement accuracy using a DMM and calculate the correction factor. The state machine does not run, the buck is held off regardless of `NO_BUCK`, and the shutdown request stays released. The status LED toggles every second, and the battery ADC pin voltage, calculated battery voltage, and input voltage are printed once per second. It works regardless of `SIMULATE_BATTERY`. Power the controller and measurement front end externally while the buck is off. Set `CAL_ADC` to 0 to resume the state machine.
- `NO_BUCK` is 0: the buck remains disabled even when the state machine requests it. Set it to 1 to allow normal buck control. This setting is independent of `DEBUG_MODE`.
- `SIMULATE_BATTERY` is 0: the controller uses the real front-end ADC reading for battery decisions. Set it to 1 to use the fixed battery voltage (`kSimulatedBatteryV`, 7.8 V); set the simulated voltage below 7.0 V to test the low-voltage exit from Grace.
- `kGracePeriodMs` and `kShutdownWatchdogMs` are 10 seconds each with `DEBUG_MODE=1`; normal values are 5 minutes and 4 minutes respectively.
- `kBootPeriodMs` sets the fixed Booting-state duration; it applies in both debug and normal modes.
- `DEBUG_PRINT` is 1: startup, periodic state, mains-voltage, and battery readings are printed. Set it to 0 to silence these debug messages.

## Bench Results

- On the Waveshare ESP32-C3 Zero with 1 µF ceramic capacitors at both ADC pins and a USB rail measured at 4.977 V, averaged readings were stable at battery inputs of 5.6, 8.0 and 8.6 V. The reported battery voltage was about 30–38 mV high at these points; this is not a full accuracy or noise characterization.
- An initial calibration check found reported battery voltage about 96–99 mV high, leading to a -97.5 mV correction. At a measured 8.0076 V, 30 readings with that correction averaged 7.998667 V, so the offset was refined to -88.6 mV. A later set of 26 readings averaged 8.013808 V at a measured 8.0077 V, leading to the current -94.7 mV offset. Verify the corrected result against a multimeter across the operating range.
- Earlier firmware testing with real ADC readings confirmed the three-reading low-battery shutdown and the 6.4 V buck-off floor warning. The threshold is 7.0 V and the new ADC-based input supervision still needs testing. Recovery can return to Idle even when the battery is low; the independent buck UVLO is intended to provide the 6 V cutoff.
- With the battery connected, removing the 5 V supply from the ADC front end while the C3 remained USB-powered produced an invalid battery reading at the ADC's apparent upper limit. This does not establish the actual pin voltage or validate the C3-unpowered case.

## Open Details

- Verify the mains-divider measurement against a multimeter, especially around the 10.0 V transition threshold, and confirm the ADC pin remains within its range.
- Re-measure the ADC front end on the PCB, including drift with temperature, and verify the 7.0 V threshold and 6.4 V buck-off floor against a multimeter.
- Verify battery takeover and the buck output under load, including an input below 8 V and a complete outage.
- Review ADC pin voltages and protection during startup and supply loss, including with the battery connected and the C3 unpowered.
- Verify on real Raspberry Pis (several models) that the 2 s power interruption in Recovery is enough for a clean restart. The 300 ms pulse was verified with an oscilloscope.
- Confirm the electrical interfaces and the GPIO mapping on the final hardware.
- Verify that `Shutdown_OK` idles low, that any old pull-up or 3.3 V rail connection is removed, and that the Pi-to-ESP interface is safe when either device is unpowered. Test the 75 ms pulse and buck cutoff on the target hardware.
- Harden the firmware against hangs and revisit recovery from controller faults without interrupting Pi power.

## Development

From the `ESP32` directory:

```sh
# PCB ESP32-C3 Mini, no RGB LED (default)
pio run
pio run -t upload

# Waveshare ESP32-C3 Zero with RGB LED
pio run -e esp32-c3-waveshare
pio run -e esp32-c3-waveshare -t upload

# Optional legacy ESP32 WROOM32
pio run -e esp32dev

pio device monitor
```

If the board re-enumerates on a different serial port, restart the monitor with `pio device monitor -p <port>`.

The controller stays inactive and prints an error if the configured GPIOs are not seven unique pins.

### Passive shutdown signal test

The `shutdown-signal-test` environment is a separate, input-only ESP32-C3
firmware. It does not run the UPS state machine or drive the request or buck
pins. Power the Pi independently; resetting or flashing the ESP can otherwise
interrupt buck power. Disconnect ESP GPIO5 from Pi GPIO4 until this test firmware
is running, since the normal firmware drives GPIO5 as an output.

Connect Pi GPIO4 to ESP GPIO5 through the series resistor, Pi GPIO17 to ESP
GPIO6 through its series resistor, and the grounds together. Pi GPIO4 must have
a pull-up, and GPIO17 must idle low. Verify the interface is safe when either
device is unpowered.

```sh
pio run -e shutdown-signal-test -t upload
pio device monitor -e shutdown-signal-test
```

Momentarily pull Pi GPIO4 low to request shutdown. The falling edge arms the
test even after GPIO4 is released; the next rising edge on GPIO6 is reported as
`Shutdown_OK captured`. An edge before a request is reported as ignored. The
test then waits for another request. A status message is printed every five
seconds. It detects the edge, not the pulse width, and latches the request
unlike the normal firmware's continuously asserted request output. Restore
the normal firmware before using the UPS.

Run the host-side state-machine test with:

```sh
g++ -std=c++17 -DCONFIG_IDF_TARGET_ESP32C3=1 -Itest/native test/native/controller_test.cpp -o /tmp/diy-ups-controller-test
/tmp/diy-ups-controller-test
g++ -std=c++17 -Itest/native test/native/shutdown_signal_test.cpp -o /tmp/diy-ups-signal-test
/tmp/diy-ups-signal-test
```
