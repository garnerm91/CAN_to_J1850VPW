# J1850 VPW → CAN Bridge (STM32L432KCU)

Reads J1850 VPW traffic via an STM32C0 serial bridge board, filters it, and republishes matching frames on CAN.

## Hardware

| Signal | Pin | Notes |
|---|---|---|
| CAN1 RX / TX | PA11 / PA12 | bxCAN, via `STM32_CAN` library |
| Activity LED | PB0 | blinks on each frame forwarded to CAN |
| UART to J1850 bridge | PB6 (TX) / PB7 (RX) | 115200 8N1, talks to the STM32C0 board |

## What it does

1. On boot, sends the STM32C0 board a `RX Mode = enable` command and waits for its ACK.
2. Continuously parses the STX/LEN/CMD/…/ETX serial protocol out of the UART buffer (handles multiple frames per pass, and naked ACK/NACK bytes).
3. For each received J1850 frame (`CMD_SEND`), checks it against a header allow-list (`filters[]`), matching the first 3 bytes — priority/type, target, source — against a value/mask pair. Set `filterEnabled = false` to pass everything through.
4. Frames that pass are repacked onto CAN: the 3 J1850 header bytes become a 29-bit extended CAN ID, the remaining payload becomes the CAN data (trailing CRC byte dropped, truncated to 8 bytes for classic CAN).

## Setup

- Board: STM32duino core, *Generic STM32L4 series → STM32L432KC*. Don't enable a USB mode — it shares PA11/PA12 with CAN.
- Library: install **STM32_CAN** (pazi88) via Library Manager.
- Keep `hal_conf_extra.h` (enables `HAL_CAN_MODULE_ENABLED`) in the same folder as the `.ino` — the STM32duino core doesn't turn on the CAN HAL by default on this board.

## Things to tune for your setup

- `CAN_BAUD` — match your CAN bus speed.
- `filters[]` — edit the match/mask table for the headers you actually want forwarded.
- CAN ID packing in `sendToCAN()` — the header→ID mapping is an arbitrary convention, not a standard; change it to fit whatever's consuming the CAN side.
- Whether the trailing CRC byte is actually present on received frames — currently assumed yes and dropped.
