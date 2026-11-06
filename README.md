# DIY UPS Controller

DIY UPS project aimed primarily at Raspberry Pi models. This repository currently contains the controller firmware, targeting the ESP32-C3-MINI. The `esp32dev` environment (ESP32 WROOM32) is kept for breadboard testing.

## Target

- Application: UPS for Raspberry Pi models 1 through 5
- Controller: ESP32-C3-MINI-V1 (160 MHz, 400 KB SRAM, 384 KB ROM, 4 MB stacked flash)
- Development environment: PlatformIO with the Arduino framework
- Default environment: `esp32-c3-devkitm-1`, with USB CDC serial enabled because the SuperMini has no UART bridge. The `esp32dev` environment (WROOM32) is also defined; change `default_envs` in `platformio.ini` or use `pio run -e esp32dev`. The pin map in `src/main.cpp` follows the build target automatically.
- I2C and SPI pins are kept free for a possible external ADC if the on-chip ADC proves too inaccurate.
- Wi-Fi and Bluetooth are not needed and are not used.
- The controller manages the power sequence: the buck stays off until the controller enables it. Independently of the firmware, the buck UVLO cuts out at a 6 V cell voltage as an emergency stop, and the charger always works.

## Signals

| Signal | Direction | C3 GPIO | WROOM32 GPIO (test) | Polarity and meaning |
| --- | --- | --- | --- | --- |
| `3V3_sense` | Input | 5 | 27 | Active-low; low indicates the Pi's 3.3 V rail is down and its shutdown is complete. Internal pull-up enabled. |
| `Request_shutdown` | Output | 6 | 16 | Active-high; assert high to request Pi shutdown and hold high throughout shutdown. Clear low before the next buck enable. Initialized low. |
| `PWR_Good` | Input | 4 | 26 | Active-high; high means 12 V is available, low means main power is lost. Sampled once per second; internal pull-down enabled. |
| `EN` (`Buck_EN`) | Output | 7 | 25 | Logically active-high enable of the buck. Hardware: the GPIO drives an N-MOSFET (Q13, AO3400A) that pulls the buck EN low, with a 100K pull-up to +5 V, so the GPIO is active-low and a gate pull-up to 3.3 V keeps the buck off while the controller boots. |
| `Status` | Output | 3 | 17 | Active-high LED drive. |
| `RGB LED` | Output | 10 | - | On-board WS2812 of the Waveshare ESP32-C3 Zero, driven with `neopixelWrite`. Same flash pattern as `Status`, with a colour per state: red for Idle (and the startup flash), green for Grace, blue for ShutDown and yellow for Recovery, at low brightness. C3 builds only (`USE_RGB_STATUS`); other boards lack this LED. |
| `ADC` (`V_Bat`) | Input | 0 | 34 | 2S cell voltage through a level-shift front end (Q12, Q14) that maps 5.5 V to 137 mV and 8.6 V to 931 mV. Linear fit of 32 measured points: gain 0.2566, offset 4.979 V. Averaged over 32 samples. 0 dB attenuation. R50 is now 20K, so the gain and offset need to be re-fitted on the final front end. |
| `V_Vcc` | Input | 1 | 35 | 5 V rail through a 390k/56k divider (about 7.96:1, 100 nF filter). Currently logged only; intended to compensate the battery reading later. |

The pin numbers are set in `src/main.cpp`; the C3 numbers are noted in the comments. GPIO2 is a strapping pin on the C3 and is left unused. The Waveshare ESP32-C3 Zero is the current C3 test board.

## State Machine

The firmware is a non-blocking state machine. State changes are printed on the serial port only when the state actually changes. `PWR_Good` is sampled once per second and held between samples, so contact bounce and noise are ignored.

### Power-up

At cold startup, sample `3V3_sense` and initialize `Request_shutdown` low and the buck off. Wait for `PWR_Good` to be high; then enable the buck and flash Status three times, 1 second on and 1 second off. Then enter Idle.

### Idle

Monitor `PWR_Good`. When it goes low, enter Grace. Flash Status for 0.5 seconds once every 5 seconds.

### Grace

Start a 3-minute timer. If `PWR_Good` returns high, return to Idle. If the timer expires, or the cell voltage is below 7.4 V for 3 consecutive 1-second readings, set `Request_shutdown` high and enter ShutDown. The battery voltage is printed once per second. Flash Status for 0.5 seconds once every 2 seconds.

### ShutDown

Start a 4-minute watchdog timer and record if `PWR_Good` returns high during this state. Keep `Request_shutdown` high; it is a command, not a feedback signal. Detect shutdown completion when `3V3_sense` goes low. On a device without a PMIC, use a separate pulled-up GPIO that is dropped low at shutdown completion. When completion is detected, or the watchdog expires first, disable the buck and enter the Recovery state below.

While in ShutDown, the battery voltage is printed once per second. If it falls below 6.4 V, a warning is printed once. This is log-only for now; it does not disable the buck.

While the buck regulator is enabled, flash Status 0.5 seconds on and 0.5 seconds off. Keep the LED off while the buck regulator is disabled.

### Recovery (power-up after ShutDown)

If `PWR_Good` returned during ShutDown, wait at least 2 seconds after disabling the buck, clear `Request_shutdown` low, then enable the buck and enter Idle so the Pi sees a definite power interruption. If power did not return during ShutDown, remain here until `PWR_Good` is high, clear `Request_shutdown` low, then enable the buck and enter Idle. While waiting, flash Status 0.5 seconds on and 0.5 seconds off.

## Watchdog

The ESP32 task watchdog (10 s) reboots a hung controller. The gate pull-up keeps the buck off until the state machine restarts, so a watchdog reboot cuts the Pi's power briefly.

## Test Configuration

These settings in `src/main.cpp` are for bench testing and must be restored for the real hardware:

- `SIMULATE_BATTERY` is 1: the ADC is skipped and a fixed battery voltage (`kSimulatedBatteryV`, 7.8 V) is used. Set it to 0 to use the real front end. Set the simulated voltage below 7.4 V to test the low-voltage exit from Grace.
- The Grace period and the ShutDown watchdog are both 10 s instead of 3 min and 4 min.
- `DEBUG_PRINT` is 1: state transitions and battery readings are printed. Set it to 0 to silence them.

## Open Details

- Re-fit the front-end gain and offset: R50 changed from 24K to 20K and the earlier fit used the WROOM32 ADC. Verify on the C3 that the 0 dB range covers the front-end output.
- Re-measure the ADC front end on the PCB, including drift with temperature, and verify the 7.4 V threshold against a multimeter.
- Decide whether to use the 5 V rail measurement to compensate the battery reading.
- Decide whether the 6.4 V floor should disable the buck instead of only logging.
- Verify on real Raspberry Pis (several models) that the 2 s power interruption in Recovery is enough for a clean restart. The 300 ms pulse was verified with an oscilloscope.
- Confirm the electrical interfaces and the GPIO mapping on the final hardware.

## Development

From the project directory:

```sh
pio run
pio run -t upload
pio device monitor
```

If the board re-enumerates on a different serial port, restart the monitor with `pio device monitor -p <port>`.

The controller stays inactive and prints an error if the configured GPIOs are not seven unique pins.
