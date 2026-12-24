Chronos-16 firmware (`fw/uart.s`) implementing 8N1 UART TX and RX using the fractional-N DPLL and edge-sync CDR, verified on `tt_um_chronos` at 60 MHz against an external UART partner (both 115200 baud and 1 Mbaud).

## Pinout, Loading, and Packet SRAM Interface

- Clock: 60 MHz (`clk`).
- Loading: Host assembles `fw/uart.s` via `sw/assembler.assemble()`, writes configuration and TX bytes into Shared Packet SRAM, loads the program into Lane 0 IMEM (`start_pc=0`) via `sw/loader.ChronosDriver`, and starts Lane 0 (`start_lanes(0x1)`).
- Pin connections on `tt_um_chronos` (Lane 0 `PIN_MAP = 0x0800`: `P0 = uio[0]`, `P2 = ui_in[3]`):
  - `uio_out[0]` (`uio_oe[0] = 1`): UART TX output (idle high = `1`).
  - `ui_in[3]` (logical pin `8`): UART RX input from external UART partner (idle high = `1`).
- Packet SRAM layout:
  - `PKT[0]`: `DPLL_CFG` half-bit period (`(PERIOD << 4) | FRAC`), e.g. `0x1047` (`PERIOD=260, FRAC=7`) for 115200 baud or `0x01E0` (`PERIOD=30, FRAC=0`) for 1 Mbaud at 60 MHz.
  - `PKT[1]`: `TX_COUNT` (`0..16` bytes to transmit).
  - `PKT[2]`: `RX_COUNT` (`0..16` bytes to receive).
  - `PKT[16 .. 16+TX_COUNT-1]`: TX bytes in bits `[7:0]`.
  - `PKT[32 .. 32+RX_COUNT-1]`: Received frames written by firmware (`bits[7:0]` = data byte, `bit[8]` = stop bit).

## Promises

1. `fw/uart.s` assembles cleanly via `sw/assembler.assemble()` with zero errors and fits in <= 128 instructions.
2. Configures Lane 0 `PIN_MAP = 0x0800`, `PIN_OUT = 0x0011` (`P0` idle high, `oe=1`), `DPLL_CFG = PKT[0]`.
3. TX phase: when `TX_COUNT > 0`, configures `PHY_CFG = 0x0080` (`LINE_MODE=0` NRZ, `PIN_DRIVE=0` push-pull, `LSB_FIRST=1`), `STUFF_CFG = 0x0090` (`WORD_BITS=9` = 10-bit frame), enables `TX_EN=1`, frames each byte `b` as `0x0200 | ((b & 0xFF) << 1)` (start `0`, 8 data bits LSB-first, stop `1`), pushes all `TX_COUNT` frames to `TX_FIFO`, waits until `!TX_BUSY`, and disables `TX_EN`. On `tt_um_chronos`, an external UART receiver decodes every transmitted byte cleanly with valid start/stop bits at both 1 Mbaud (`0x01E0`) and 115200 baud (`0x1047`).
4. RX phase: when `RX_COUNT > 0`, configures `PHY_CFG = 0x00A0` (`LINE_MODE=0` NRZ, `SYNC_MODE=1` edge-reset CDR, `LSB_FIRST=1`, `RX_ON_P0=0` reading `P2`), `STUFF_CFG = 0x0090` (`WORD_BITS=9` = 10-bit frame). For each of the `RX_COUNT` bytes: waits for start-bit falling edge on `P2`, enables `RX_EN` (resetting PHY state cleanly per byte so start-bit sync aligns to bit 0), pops the 10-bit word `{stop, data[7:0], start}`, shifts right by 1 (`{stop, data[7:0]}`), disables `RX_EN`, and writes the result to `PKT[32 + i]`.
5. Executes `HALT` once TX and RX phases complete, leaving `uio_out[0] == 1, uio_oe[0] == 1` (idle MARK) and raising `halted_inst[0]`.
6. Verified on `tt_um_chronos` in simulation with an external UART partner at 60 MHz for both multi-byte TX and multi-byte RX (including `0x00`, `0xFF`, `0x55`, `0xA5`) at 1 Mbaud and 115200 baud, keeping total simulation well under 70,000 cycles.
