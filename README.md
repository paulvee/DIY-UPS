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
| `3V3_sense` | Input | 6 | 27 | Active-low; low indicates the Pi's 3.3 V rail is down and its shutdown is complete. Internal pull-up enabled. |
| `Request_shutdown` | Output | 5 | 16 | Active-high; assert high to request Pi shutdown and hold high throughout shutdown. Clear low before the next buck enable. Initialized low. |
| `PWR_Good` | Input | 4 | 26 | Active-high; high means 12 V is available, low means main power is lost. The external R27 27k/R28 10k divider produces about 3.24 V at 12 V and 2.99 V at 11.08 V; R29 10k is in series with the ESP input. Sampled once per second with the internal pull disabled so it does not load the divider. |
| `EN` (`Buck_EN`) | Output | 7 | 25 | Logically active-high enable of the buck. Hardware: the GPIO drives an N-MOSFET (Q13, AO3400A) that pulls the buck EN low, with a 100K pull-up to +5 V, so the GPIO is active-low and a gate pull-up to 3.3 V keeps the buck off while the controller boots. |
| `Status` | Output | 3 | 17 | Active-high drive for the PCB status LED (D11). |
| `RGB LED` | Output | 10 | - | On-board WS2812 of the Waveshare ESP32-C3 Zero, driven with `neopixelWrite`. Same flash pattern as `Status`, with a colour per state: red for Idle (and the startup flash), green for Grace, blue for ShutDown and yellow for Recovery, at low brightness. Enabled only for the Waveshare environment. |
| `ADC` (`V_Bat`) | Input | 0 | 34 | 2S cell voltage through a level-shift front end (Q12, Q14) that maps 5.5 V to 102 mV and 8.6 V to 689 mV. Linear fit of 32 measured points at a 5.00 V supply (R50 = 20K): gain 0.18974, offset 4.973 V. Averaged over 32 samples, with a 1 ms delay per sample. A -0.0947 V calibration offset is currently applied. 0 dB attenuation. No rail-voltage compensation is applied; the separate mains monitor is used for supply supervision. A 1 µF ceramic capacitor at the pin was used in bench testing. |
| `ADC` (`V_Mains`) | Input | 1 | 35 | With `MAINS_TEST_5V=1`, monitors the 5 V rail through the existing 390k/56k divider. With `MAINS_TEST_5V=0`, monitor 12 V through a 1.1M upper / 56k lower divider; connect 12 V through 1.1M to the pin, and 56k from the pin to ground. That produces about 0.581 V at 12 V. Both modes average 32 samples with a 1 ms delay per sample and use 0 dB attenuation. Checked every 5 seconds in Idle, Grace, and Recovery; a 1 µF ceramic filter capacitor at the pin was used in bench testing. |

The pin numbers are set in `src/main.cpp`; the C3 numbers are noted in the comments. GPIO2 is a strapping pin on the C3 and is left unused. The PCB uses the generic C3 configuration and its status LED; it does not use the Waveshare RGB LED.

## State Machine

The firmware is a non-blocking state machine. The current state is printed once per second. `PWR_Good` is sampled once per second and held between samples; after entering Grace, it must remain high for 5 seconds before returning to Idle. The monitored input is averaged over 32 ADC samples and checked every 5 seconds.

### Power-up

At cold startup, sample `3V3_sense` and initialize `Request_shutdown` low and the buck off. Wait for `PWR_Good` to be high; then enable the buck and flash Status three times, 1 second on and 1 second off. Then enter Idle.

### Idle

Monitor `PWR_Good` and the input voltage. A low `PWR_Good` normally enters Grace. With `MAINS_TEST_5V=0`, a measured input below 10.0 V immediately asserts `Request_shutdown` and enters ShutDown. This cutoff is disabled in 5 V test mode. Flash Status for 0.5 seconds once every 5 seconds.

### Grace

Start a 3-minute timer. If `PWR_Good` stays high for 5 seconds, return to Idle; with `MAINS_TEST_5V=0`, this also requires an input of at least 10.0 V. In that production mode, an input below 10.0 V immediately asserts `Request_shutdown` and enters ShutDown, bypassing the remaining Grace period. Otherwise, if the timer expires or the cell voltage is below 7.4 V for 3 consecutive 1-second readings, set `Request_shutdown` high and enter ShutDown. Cell and input voltages are printed together every 5 seconds. Flash Status for 0.5 seconds once every 2 seconds.

### ShutDown

Start a 4-minute watchdog timer and record if `PWR_Good` returns high during this state. Keep `Request_shutdown` high; it is a command, not a feedback signal. Detect shutdown completion when `3V3_sense` goes low. On a device without a PMIC, use a separate pulled-up GPIO that is dropped low at shutdown completion. When completion is detected, or the watchdog expires first, disable the buck and enter the Recovery state below.

While in ShutDown, the battery voltage is printed once per second. If it falls below 6.4 V, a warning is printed once. This is log-only for now; it does not disable the buck. Flash Status 0.5 seconds on and 0.5 seconds off while the battery is at or above 6.4 V; keep it on without flashing while the battery is below 6.4 V.

While the buck regulator is enabled, flash Status 0.5 seconds on and 0.5 seconds off, except for the low-voltage indication above. Keep the LED off while the buck regulator is disabled, except while flashing in Recovery.

### Recovery (power-up after ShutDown)

If `PWR_Good` returned during ShutDown, wait at least 2 seconds after disabling the buck; otherwise, remain here until `PWR_Good` is high. With `MAINS_TEST_5V=0`, also keep the buck off until the measured input is at least 10.0 V. Then clear `Request_shutdown` low, enable the buck, and enter Idle. While waiting, flash Status 0.5 seconds on and 0.5 seconds off.

## Watchdog

The controller loop is not registered with the ESP32 task watchdog, to avoid a loop-watchdog reboot interrupting power to the Pi. A hung loop will therefore not be recovered by this watchdog and may leave the UPS unable to respond to power loss or a low battery. The independent buck UVLO remains the battery-protection backstop. Great care should be taken to prevent a hung procces (ADC read) or condition during operation.

Other reset causes, including the ESP32 framework's interrupt watchdog, can still reboot the controller. The gate pull-up and startup sequence turn the buck off during a reset, interrupting Pi power. This is separate from the ShutDown state timeout described above, which remains enabled.

## Test Configuration

These settings in `src/main.cpp` are for bench testing and must be restored for the real hardware:

- `CAL_ADC` is 1: the state machine does not run, the buck is held off regardless of `NO_BUCK`, and the shutdown request stays low. The status LED toggles every second, and the battery ADC pin voltage and calculated battery voltage are printed once per second. It works regardless of `SIMULATE_BATTERY`. Power the controller and measurement front end externally while the buck is off. Set `CAL_ADC` to 0 to resume the state machine.
- `NO_BUCK` is 0: the buck remains disabled even when the state machine requests it. Set it to 1 to allow normal buck control. This setting is independent of `DEBUG_MODE`.
- `MAINS_TEST_5V` is 1: use the existing 5 V rail and 390k/56k divider, display cell and input voltages together every 5 seconds, and disable the 10 V cutoff and Recovery interlock. After replacing the 390k resistor with 1.1M and connecting the 12 V input, set it to 0 to activate 12 V monitoring and shutdown protection.
- `SIMULATE_BATTERY` is 0: the controller uses the real front-end ADC reading for battery decisions. Set it to 1 to use the fixed battery voltage (`kSimulatedBatteryV`, 7.8 V); set the simulated voltage below 7.4 V to test the low-voltage exit from Grace.
- The Grace period and the ShutDown watchdog are both 10 s instead of 3 min and 4 min.
- `DEBUG_PRINT` is 1: startup, periodic state, mains-voltage, and battery readings are printed. Set it to 0 to silence these debug messages.

## Bench Results

- On the Waveshare ESP32-C3 Zero with 1 µF ceramic capacitors at both ADC pins and a USB rail measured at 4.977 V, averaged readings were stable at battery inputs of 5.6, 8.0 and 8.6 V. The reported battery voltage was about 30–38 mV high at these points; this is not a full accuracy or noise characterization.
- An initial calibration check found reported battery voltage about 96–99 mV high, leading to a -97.5 mV correction. At a measured 8.0076 V, 30 readings with that correction averaged 7.998667 V, so the offset was refined to -88.6 mV. A later set of 26 readings averaged 8.013808 V at a measured 8.0077 V, leading to the current -94.7 mV offset. Verify the corrected result against a multimeter across the operating range.
- With real ADC readings enabled, three consecutive readings below 7.4 V in Grace triggered ShutDown, and a reading below 6.4 V in ShutDown produced the log-only warning. The test ShutDown timeout then led to Recovery. Recovery can return to Idle even when the battery is low; the independent buck UVLO is intended to provide the 6 V cutoff.
- With the battery connected, removing the 5 V supply from the ADC front end while the C3 remained USB-powered produced an invalid battery reading at the ADC's apparent upper limit. This does not establish the actual pin voltage or validate the C3-unpowered case.

## Open Details

- Verify the mains-divider measurement against a multimeter, especially around the 10.0 V shutdown threshold, and confirm the ADC pin remains within its range.
- Re-measure the ADC front end on the PCB, including drift with temperature, and verify the 7.4 V threshold against a multimeter.
- Review ADC pin voltages and protection during startup and supply loss, including with the battery connected and the C3 unpowered.
- Decide whether the 6.4 V floor should disable the buck instead of only logging.
- Verify on real Raspberry Pis (several models) that the 2 s power interruption in Recovery is enough for a clean restart. The 300 ms pulse was verified with an oscilloscope.
- Confirm the electrical interfaces and the GPIO mapping on the final hardware.
- Harden the firmware against hangs and revisit recovery from controller faults without interrupting Pi power.

## Development

From the project directory:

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
