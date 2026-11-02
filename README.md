# DIY UPS Controller

DIY UPS project aimed primarily at Raspberry Pi models. This repository currently contains the controller firmware, targeting the ESP32-C3-MINI.

## Project Status

The project is at its initial setup stage. PlatformIO with the Arduino framework is the selected development environment.

## Hardware

- Purchased board: ESP32-C3 SuperMini development board (generic listing)
- PlatformIO profile: `esp32-c3-devkitm-1` as a compatible ESP32-C3 build target
- Antenna: onboard antenna option shown on the listing
- Exact flash size and pin mapping: to be verified against the delivered board
- UPS design details: to be added

## Development

From the project directory:

```sh
pio run
pio run -t upload
pio device monitor
```
