# BX39 MIRAGE Main MCU PlatformIO Project

PlatformIO wrapper for the MIRAGE Main MCU firmware targeting the ESP32-C5 on the BX39 MIRAGE Main MCU PCB.

## Build

```bash
pio run
```

The project uses a local ESP32-C5 board profile:

```text
boards/mirage_esp32c5_16mb.json
```

That profile matches the detected Main MCU hardware:

- ESP32-C5
- 240 MHz CPU
- 320 KB RAM
- 16 MB flash

## Flash

The normal ESP32-C5 USB/JTAG stub upload was unreliable on the tested board, so this repo includes a ROM-loader chunked flashing helper:

```bash
./flash_main_mcu_chunks.sh
```

The script builds the firmware, writes the bootloader and partition table, then flashes the app image in 32 KB chunks from `0x10000` onward.

If the board is not visible as `/dev/ttyACM0`, put it into download mode by holding `BOOT`, pressing and releasing `RESET`/`EN`, then releasing `BOOT` after a short delay.
