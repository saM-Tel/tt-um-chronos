Chronos-16 PS/2 keyboard host receiver firmware (`fw/ps2.s`) on `tt_um_chronos` Lane 0 at 60 MHz: it receives 11-bit PS/2 frames on CLK=P0 (`uio[0]`) and DATA=P1 (`uio[1]`) from an external keyboard, validates start/parity/stop, and stores the decoded bytes in Shared Packet SRAM.

```python
# fw/ps2.s — Chronos-16 assembly, assembled with sw/assembler.assemble()
# Host writes PKT[0] (count), loads the program into Lane 0 IMEM at PC=0
# with sw/loader.ChronosDriver, and starts Lane 0 with start_lanes(0x1).
```

Pin map: CSR 0 `PIN_MAP = 0x0010` (P0=`uio[0]`, P1=`uio[1]`). Firmware is receive-only: it never drives P0 or P1 (`uio_oe[0:1] == 0` at all times after startup), relying on external pull-ups. No PHY/DPLL configuration is used; timing comes from the keyboard's own clock and the two-stage pin synchronizer.

Packet SRAM layout:

| Address | Direction | Meaning |
|---|---|---|
| `PKT[0]` | Host -> FW | `COUNT`: number of frames to receive, 1..16 |
| `PKT[16..15+COUNT-1]` | FW -> Host | Received data bytes (LSB-first on the wire), in frame order |
| `PKT[32]` | FW -> Host | `STATUS`: 0 = all frames valid, 1 = parity error, 2 = framing error (bad start/stop), 3 = timeout |
| `PKT[33]` | FW -> Host | `ERROR_FRAME`: index (0-based) of the first bad frame when STATUS is 1 or 2, else 0 |
| `PKT[34]` | FW -> Host | `GOT`: number of frames stored before halting |

Promises:

1. `fw/ps2.s` assembles cleanly via `sw/assembler.assemble()` to <= 512 words. The host writes `PKT[0]`, loads Lane 0 at `PC=0`, and starts Lane 0 (`start_lanes(0x1)`); on completion the firmware writes `PKT[32..34]`, raises the lane IRQ, and executes `HALT`.
2. For each frame, firmware waits for a falling edge on P0 (CLK), then samples P1 (DATA). It collects 11 bits in order: start (must be 0), 8 data bits LSB-first, parity (odd parity over the 8 data bits: parity bit = NOT XOR of data bits), stop (must be 1). It does not require any particular clock rate up to 60 kHz; it reacts to CLK edges only, so a one-cycle clock stretch or a missed sample does not corrupt the count.
3. On a valid frame the byte is stored at `PKT[16+frame_index]` and `GOT` increments. On a parity error, `STATUS=1`, `ERROR_FRAME` is set, frames already stored stay, and firmware halts without storing the bad byte. On a start or stop violation, `STATUS=2` with the same halt behaviour.
4. If no CLK falling edge arrives within 600,000 cycles (10 ms at 60 MHz) while waiting for a frame, firmware writes `STATUS=3`, `GOT` as stored so far, and halts. A timeout mid-frame (no edge for 600,000 cycles after the first bit) is also `STATUS=3`.
5. Firmware never drives `uio[0]` or `uio[1]`, and never writes `PKT[0]` or any address other than `PKT[16..15+COUNT-1]`, `PKT[32]`, `PKT[33]`, `PKT[34]`. Verified against `chip.ps2_keyboard` on `uio[0]`/`uio[1]` at 12.5 kHz, including a multi-byte scan-code sequence, a corrupted-parity frame, and a no-edge timeout.
6. Test runtime: `tests/fw_ps2_test.py` uses half=500 (60 kHz) for every frame-driven test except one 12.5 kHz smoke case (the multi-byte scan-code sequence at half=2400), so the suite finishes comfortably under 120 s. The three Promise 4 timeout tests keep their 600,000-cycle waits (the contract timeout) and return as soon as the lane halts; no extra idle steps are added.
