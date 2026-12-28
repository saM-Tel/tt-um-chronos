Chronos-16 JTAG TAP controller firmware (`fw/jtag.s`) on `tt_um_chronos` Lane 0 at 60 MHz: it drives TCK, TMS and TDI, samples TDO, walks the 16-state TAP controller, reads the device IDCODE, and shifts a data register through BYPASS.

```python
# fw/jtag.s — Chronos-16 assembly, assembled with sw/assembler.assemble()
# Host writes PKT[0..3], loads the program into Lane 0 IMEM at PC=0 with
# sw/loader.ChronosDriver, and starts Lane 0 with start_lanes(0x1).
```

Pin map: CSR 0 `PIN_MAP = 0x3210`, so P0=`uio[0]` = TCK, P1=`uio[1]` = TMS, P2=`uio[2]` = TDI, P3=`uio[3]` = TDO (input only, never driven). TCK is 1 MHz: 60 cycles per period, with TMS/TDI changed only while TCK is low, at least 15 cycles before the rising edge. TDO is sampled after the falling edge of TCK. Firmware uses `SYNCDL`/`ADDDL`/`WAITDL` for the TCK half-periods so `LATE == 0` on every clock.

Packet SRAM layout:

| Address | Direction | Meaning |
|---|---|---|
| `PKT[0]` | Host -> FW | `DR_DATA_LO`: BYPASS data word, low 16 bits (first 16 bits shifted, LSB first) |
| `PKT[1]` | Host -> FW | `DR_DATA_HI`: BYPASS data word, high 16 bits |
| `PKT[2]` | Host -> FW | `DR_BITS`: BYPASS shift length, 1..32 (use 32 for a full word) |
| `PKT[3]` | Host -> FW | `RESERVED`, ignored |
| `PKT[16]` | FW -> Host | `STATUS`: 0 = IDCODE read and BYPASS shift completed, 1 = IDCODE was `0x00000000` or `0xFFFFFFFF` (no device / stuck bus) |
| `PKT[17]` | FW -> Host | `IDCODE_LO`: captured IDCODE, low 16 bits |
| `PKT[18]` | FW -> Host | `IDCODE_HI`: captured IDCODE, high 16 bits |
| `PKT[19]` | FW -> Host | `BYPASS_RX_LO`: bits shifted out during the BYPASS shift, low 16 bits |
| `PKT[20]` | FW -> Host | `BYPASS_RX_HI`: bits shifted out during the BYPASS shift, high 16 bits |

Promises:

1. `fw/jtag.s` assembles cleanly via `sw/assembler.assemble()` to <= 512 words. The host writes `PKT[0..3]`, loads Lane 0 at `PC=0`, and starts Lane 0 (`start_lanes(0x1)`); on completion firmware writes `PKT[16..20]`, raises the lane IRQ, and executes `HALT`.
2. Startup: firmware drives TCK low, then applies at least 5 TMS-high TCK cycles to force Test-Reset, followed by one TMS-low cycle into Run-Test/Idle. It then shifts IR `0x01` (IDCODE) LSB-first, captures the 32-bit DR on the subsequent DR shift, and shifts IR `0xFF` (BYPASS) before the BYPASS data shift.
3. The BYPASS shift shifts `PKT[0..1]` LSB-first for `PKT[2]` bits, sampling TDO on each falling edge into `PKT[19..20]` (first bit received is bit 0). Firmware then applies at least one TMS-high cycle into Update-DR and returns to Run-Test/Idle before halting.
4. `STATUS=0` only if the captured IDCODE is neither `0x00000000` nor `0xFFFFFFFF`; otherwise `STATUS=1` and the captured value is still reported in `PKT[17..18]`. Firmware never drives P3, never changes TMS or TDI while TCK is high, and never writes `PKT[0..3]`. Verified against `chip.jtag_target` (`tck=uio[0]`, `tms=uio[1]`, `tdi=uio[2]`, `tdo=uio[3]`).
