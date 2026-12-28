Chronos-16 firmware (`fw/eth10.s`) implementing 10BASE-T (IEEE 802.3 Clause 14) half-duplex Ethernet on `tt_um_chronos` at 60 MHz: it transmits preamble, SFD and a frame with hardware Manchester encoding and a hardware CRC-32 FCS, then receives an echoed frame with the hardware window-locked Manchester CDR, the hardware sync-word matcher and a hardware CRC-32 residue check.

## Pinout, loading, and packet SRAM interface

- Clock: 60 MHz (`clk`).
- Loading: host assembles `fw/eth10.s` via `sw/assembler.assemble()`, writes the frame length and frame bytes to Shared Packet SRAM, loads the program into Lane 0 IMEM (`start_pc=0`) via `sw/loader.ChronosDriver`, and starts Lane 0 (`start_lanes(0x1)`).
- Lane 0 `PIN_MAP = 0x0010`: `uio[0]` (`P0`) is the single Manchester line, driven push-pull by the PHY and sampled by the PHY. No other pins are used.
- Packet SRAM layout:
  - `PKT[0]`: `NLEN` (`1..64`), the frame length in bytes, used for both the transmitted frame and the expected echoed frame.
  - `PKT[16 .. 16+NLEN-1]`: frame bytes to transmit (destination, source, type/length, payload; no preamble, SFD or FCS).
  - `PKT[32 .. 32+NLEN-1]`: received frame bytes written by the firmware.
  - `PKT[4]`: status (`0` success, `1` CRC error, `2` receive timeout, `3` sync/stuff error).

## Promises

1. `fw/eth10.s` assembles cleanly via `sw/assembler.assemble()` with zero errors and fits in <= 256 instructions.
2. The firmware configures Lane 0 with `PIN_MAP = 0x0010`, `DPLL_CFG = 0x0030` (half-bit period 3 cycles, 10 Mbit/s at 60 MHz), `CRC_POLY = 0xEDB88320` (CSR 8/9), and transmits with `PHY_CFG = 0x4883` (Manchester, push-pull P0, free-running TX, LSB-first, AUTO_CRC_TX, RX_ON_P0) and `STUFF_CFG = 0x7D80` (`WORD_BITS=8`, `CRC_WIDTH=31`, `CRC_DIR=1`, no stuffing).
3. Transmit: it enables TX with `PHY_RST` and FIFO flush, pushes seven `0x55` preamble words and one `0xD5` SFD word, waits for `!TX_BUSY`, then sets `CRC_STATE = 0xFFFFFFFF` (CSR 10/11) and pushes the `NLEN` frame bytes from `PKT[16..]`, waiting for `!TX_BUSY`. It then clears `AUTO_CRC_TX`, reads `CRC_STATE`, XORs it with `0xFFFFFFFF`, pushes the four FCS bytes least-significant byte first, waits for `!TX_BUSY`, and disables TX. The hardware CRC steps only on frame bits; preamble and SFD do not enter the FCS.
4. Receive: it configures `PHY_CFG = 0x50C3` (Manchester, window-locked CDR `SYNC_MODE=2`, LSB-first, AUTO_CRC_RX, RX_ON_P0), `STUFF_CFG = 0xFD80` (as transmit, plus `MATCH_EN`), `MATCH = 0xFFD5` (CSR 7, mask `0xFF`, value `0xD5`), sets `CRC_STATE = 0xFFFFFFFF`, and enables RX with `PHY_RST` and FIFO flush. Preamble bits do not step the CRC while `MATCH_EN == 1`; the match on the SFD clears `MATCH_EN` and resets the bit count.
5. On `SYNC_HIT` the firmware pops `NLEN` frame words into `PKT[32..]`, pops and discards four FCS words, reads `CRC_STATE`, and writes status `0` if `CRC_STATE == 0x00000000` (valid residue), else status `1`. If no `SYNC_HIT` occurs within 4096 cycles it writes status `2`; if `STUFF_ERR` or `CODE_ERR` is set before the frame completes it writes status `3`. On any non-zero status the received PKT area is left unwritten. The firmware then disables RX, executes `HALT` and raises the lane IRQ.
6. Verified on `tt_um_chronos` in simulation at 60 MHz against a pin-exact Manchester partner on `uio[0]`: the partner checks the transmitted preamble, SFD, frame bytes and FCS bit-for-bit (Manchester decoding, 10 Mbit/s timing), echoes the frame back, and the test checks `PKT[4]`, `PKT[32..]`, IRQ/halt status and total simulation below 200000 cycles. A second run echoes a frame with one corrupted FCS bit and expects status `1`.
