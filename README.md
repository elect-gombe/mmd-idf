# ESP32-S3 MMD player (port of elect-gombe/esp32_mmd)

## Current state (baseline, ~50fps)
- ESP32-S3-DevKitC-1 (N8R8, 8MB octal PSRAM)
- ILI9341 320x240 (MSP2807), SPI2 @ 80MHz QIO
- CPU 240MHz
- I-cache 32KB/64B, D-cache 64KB/64B
- PSRAM 80MHz: textures, pointvec/polyvec/point_uv/bone_index,
  motion/mixedbone/bones, materiallist/texturelist
- Hot data in internal SRAM: g_drawbuff (DMA), g_zbuff, poly_transed, tri, bl
- DRAW_NLINES 60 (2x30 SPI transactions, 4 chunks)
- Hot functions in IRAM, -O3 -funroll-loops -fno-exceptions -fno-rtti
- Measured: ~50fps (PROF total ~20ms)

## Pins
| LCD | ESP32 |
|---|---|
| 1 VCC | 5V / 3V3 |
| 2 GND | GND |
| 3 CS | GPIO14 |
| 4 RST | GPIO13 |
| 5 DC | GPIO12 |
| 6 MOSI | GPIO11 |
| 7 SCK | GPIO10 |
| 8 LED | GPIO9 |
| 9 MISO | GPIO46 |

## Build
```bash
cd ~/esp/esp-idf && source export.sh
cd <this dir>
idf.py build
idf.py -p /dev/cu.usbmodem11101 flash
```

## Profile
`PROF bl=... vert=... draw=... gen=... spi=... total=... fps=...`
