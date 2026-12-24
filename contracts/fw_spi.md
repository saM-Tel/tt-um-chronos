Chronos-16 firmware (`fw/spi.s`) implementing a full-duplex SPI Controller supporting all four SPI modes (Mode 0, 1, 2, 3) via `lane_phy` clocked push-pull mode, verified on `tt_um_chronos` at 60 MHz against external SPI Mode 0-3 targets.

## Pinout, Loading, and Packet SRAM Interface

- Clock: 60 MHz (`clk`).
- Loading: Host assembles `fw/spi.s` via `sw/assembler.assemble()`, writes mode/timing/TX bytes to Shared Packet SRAM, loads the program into Lane 0 IMEM (`start_pc=0`) via `sw/loader.ChronosDriver`, and starts Lane 0 (`start_lanes(0x1)`).
- Pin connections on `tt_um_chronos` (Lane 0 `PIN_MAP = 0x3210`):
  - `uio[0]` (`P0`): `MOSI` (output, `oe=1`).
  - `uio[1]` (`P1`): `SCK` (output, `oe=1`, idle level = `CPOL`).
  - `uio[2]` (`P2`): `MISO` (input, `oe=0`, driven by external SPI target).
  - `uio[3]` (`P3`): `CS_N` (output, `oe=1`, active low).
- Packet SRAM layout:
  - `PKT[0]`: `SPI_MODE` (`0`: CPOL=0/CPHA=0, `1`: CPOL=0/CPHA=1, `2`: CPOL=1/CPHA=0, `3`: CPOL=1/CPHA=1).
  - `PKT[1]`: `DPLL_CFG` half-bit period (e.g. `0x0060` -> `PERIOD=6`, 5 MHz SCK at 60 MHz, giving clean margin across the 2-FF `uio_in` synchronizer on `MISO`).
  - `PKT[2]`: `NBYTES` (`1..16` bytes to transfer full-duplex).
  - `PKT[16 .. 16+NBYTES-1]`: TX bytes (`[7:0]`, shifted MSB-first).
  - `PKT[32 .. 32+NBYTES-1]`: Received MISO bytes written by firmware (`[7:0]`).

## Promises

1. `fw/spi.s` assembles cleanly via `sw/assembler.assemble()` with zero errors and fits in <= 128 instructions.
2. Configures Lane 0 `PIN_MAP = 0x3210`, `DPLL_CFG = PKT[1]`, `STUFF_CFG = 0x0070` (`WORD_BITS=7` = 8-bit MSB-first words), and constructs `PHY_CFG = 0x0418 | ((mode & 2) << 7) | ((mode & 1) << 9)` (`PIN_DRIVE=3` clocked `P0`+`P1`, `DUPLEX=1`, `LSB_FIRST=0`, `CPOL=mode[1]`, `CPHA=mode[0]`).
3. Sets `CS_N` (`P3`) high (`1`) and `SCK` (`P1`) to `CPOL` idle before asserting `CS_N` low (`0`). Enables `TX_EN | RX_EN` (with `PHY_RST` and FIFO flush), transfers all `NBYTES` bytes full-duplex (pushing `PKT[16+i]` to `TX_FIFO`, waiting for RX word, popping and storing into `PKT[32+i]`), waits for `!TX_BUSY`, disables PHY, drives `CS_N` high (`1`) with `SCK` at `CPOL`, and executes `HALT`.
4. Verified on `tt_um_chronos` in simulation at 60 MHz against external SPI target models for **all four modes (Mode 0, Mode 1, Mode 2, Mode 3)**, checking that:
   - `SCK` idles at `CPOL` before `CS_N` falls and after `CS_N` rises,
   - External target receives exact MSB-first MOSI bytes on the correct sampling edge for each `(CPOL, CPHA)` mode,
   - Firmware captures exact MSB-first MISO bytes from the external target into `PKT[32 .. 32+NBYTES-1]`, including `0x00`, `0xFF`, `0xA5`, `0x3C`.
