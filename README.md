# USB to N64 gamepad adapter

This adapter allows you to use USB gamepads with a Nintendo 64 (N64) console.

Features:

- Support for Xbox 360 Wired, Xbox One, and HID gamepads
- Support for USB mice and USB keyboards (Randnet keyboard emulation)
- Support for composite USB keyboard + mouse receivers (e.g., Logitech K400+) with live mode switching via the Pico `BOOTSEL` button
- Controller (memory) pak support (saved to Raspberry Pi Pico flash on console power off)
- Rumble pak support for Xbox 360 Wired and Xbox One gamepads
- Joybus firmware version query, OTA firmware updates, and remote BOOTSEL reboot (see [docs/OTA_PROTOCOL.md](docs/OTA_PROTOCOL.md))

## Build

You will need:

- one Raspberry Pi Pico board
- a Micro-USB host OTG cable with power (OTG Y cable)
- a cable from an old N64 controller or an N64 controller extension cable
- one of the supported USB gamepads, mice, or keyboards
- a power supply for the Raspberry Pi Pico

Cut the cable from the old gamepad or extension cable, strip the white (data) and black (ground) wires. Cut off the red (power) wire — it is not needed. Solder the cable to the Raspberry Pi Pico board: black wire (ground) to the `GND` pad, white wire (N64 controller data) to the `GP14` pad. Flash the adapter firmware to the board.

> **Note:** Wire colors can vary on third-party N64 extension cables — verify the Data and GND pins with a multimeter before soldering.

Optional 3D-printable enclosure STL files are available in the [case/](case/) directory.

## Usage

Build or download the firmware (`.uf2`) from releases and upload it to the Raspberry Pi Pico.

Connect the board cable to the N64 and connect the OTG Y cable to the board. Connect the USB device to the USB host port of the OTG Y cable, and connect the OTG Y cable to a power supply.

Turn on your game console.

- **Gamepads (Xbox / HID):** Press the Pico's on-board `BOOTSEL` button (or the Xbox button on Xbox gamepads) to toggle between Controller (Memory) Pak mode (slow LED blink, 1 s) and Rumble Pak mode (fast LED blink, 0.5 s). Controller Pak data is saved automatically when the console is turned off — keep the Pico powered for about 1 second after powering off the N64 so dirty sectors finish flushing to flash.
- **Composite keyboard + mouse receivers (e.g., Logitech K400+):** When a single receiver exposes both a keyboard and a mouse, the adapter starts in Keyboard mode (slow LED blink, 1 s). Press the Pico's on-board `BOOTSEL` button to switch between Keyboard mode and Mouse mode (fast LED blink, 0.5 s).

## Firmware Updates (Joybus OTA)

Starting from firmware `1.1.0`, a compatible N64 ROM manager or homebrew utility can query the adapter version and short Git commit hash, reboot into USB BOOTSEL mode, and update the firmware directly over the Joybus port.

- Use the raw binary image `usb2n64_adapter.bin` (not `.uf2` or `.elf`).
- Updates are written to a staging slot (`0x080000`), validated (RP2040 `boot2` CRC-32, vector table, and full IEEE CRC-32), copied to the active slot, verified, and booted automatically. Controller Pak data at `0x1F8000` is preserved.
- Full protocol specification: [docs/OTA_PROTOCOL.md](docs/OTA_PROTOCOL.md).

## Photos

<img src="pics/IMG_20220508_175714.jpg" width="480" />

<img src="pics/IMG_20220508_180024.jpg" width="480" />

<img src="pics/IMG_20220508_180548.jpg" width="480" />

<img src="pics/IMG_20220508_181527.jpg" width="480" />

<img src="pics/IMG_20220508_181830.jpg" width="480" />

<img src="pics/IMG_20220508_183351.jpg" width="480" />

<img src="pics/IMG_20220508_183610.jpg" width="480" />

<img src="pics/IMG_20220508_183708.jpg" width="480" />

<img src="pics/IMG_20220620_125807.jpg" width="480" />

<img src="pics/IMG_20220620_125832.jpg" width="480" />

<img src="pics/IMG_20220620_160702.jpg" width="480" />

<img src="pics/IMG_20220620_160734.jpg" width="480" />

<img src="pics/IMG_20220705_162936.jpg" width="480" />

<img src="pics/IMG_20220705_163001.jpg" width="480" />

<img src="pics/IMG_20220705_163022.jpg" width="480" />
