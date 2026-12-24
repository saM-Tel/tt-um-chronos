Chronos-16 firmware (`fw/i2c.s`) implementing an open-drain I2C Controller supporting both 100 kHz and 400 kHz via hardware deadline scheduling (`SYNCDL`, `ADDDL`, `PINOD.AT`), ACK/NACK checking, repeated-START, and clock stretching, verified on `tt_um_chronos` at 60 MHz against an external I2C target.

## Pinout, Loading, and Packet SRAM Interface

- Clock: 60 MHz (`clk`).
- Loading: Host assembles `fw/i2c.s` via `sw/assembler.assemble()`, writes transaction parameters into Shared Packet SRAM, loads the program into Lane 0 IMEM (`start_pc=0`) via `sw/loader.ChronosDriver`, and starts Lane 0 (`start_lanes(0x1)`).
- Pin connections on `tt_um_chronos` (Lane 0 `PIN_MAP = 0x0010`):
  - `uio[0]` (`P0`): `SDA` (open-drain: drives `uio_oe[0]=1, uio_out[0]=0` for `0`; releases `uio_oe[0]=0` for `1`; external pull-up pulls `uio_in[0]` to `1` when neither controller nor target drives low).
  - `uio[1]` (`P1`): `SCL` (open-drain with external pull-up; target may hold `uio_in[1]=0` for clock stretching).
- Packet SRAM layout:
  - `PKT[0]`: `QUARTER_CYCLES` (`150` for 100 kHz = 600 cycles/bit; `38` for 400 kHz = 152 cycles/bit at 60 MHz).
  - `PKT[1]`: `ADDR_7BIT` (7-bit I2C target address in `[6:0]`).
  - `PKT[2]`: `WR_LEN` (`0..8`, write bytes at `PKT[16 .. 16+WR_LEN-1]`).
  - `PKT[3]`: `RD_LEN` (`0..8`, read bytes stored to `PKT[32 .. 32+RD_LEN-1]`).
  - `PKT[4]`: Output status written by firmware before `HALT`: `0` = all ACKs succeeded, `1` = NACK received.

## Promises

1. `fw/i2c.s` assembles cleanly via `sw/assembler.assemble()` with zero errors and fits in <= 256 instructions.
2. Uses strictly open-drain signaling (`PINOD`/`PINOD.AT` — never drives `uio_oe=1, uio_out=1` on `SDA` or `SCL`) and hardware deadline scheduling (`SYNCDL`, `ADDDL`, `PINOD.AT`, `WAITDL`) for exact quarter-bit timing.
3. Implements full I2C controller framing:
   - Bus idle (`SDA=Z, SCL=Z`) -> START (`SDA=0`, `+Q`, `SCL=0`).
   - If `WR_LEN > 0`: sends `(ADDR_7BIT << 1) | 0` MSB-first, checks ACK bit (`SDA==0` on SCL high); if NACK, issues STOP, writes `PKT[4]=1`, and executes `HALT`. Sends all `WR_LEN` bytes from `PKT[16..]` checking ACK after each.
   - If `RD_LEN > 0`: issues Repeated-START (if `WR_LEN > 0`: `SDA=Z, +Q, SCL=Z, +Q, SDA=0, +Q, SCL=0`) or START, sends `(ADDR_7BIT << 1) | 1`, checks ACK, then reads `RD_LEN` bytes MSB-first (sending `ACK=0` after bytes `0..RD_LEN-2` and `NACK=1` after final byte `RD_LEN-1`), storing them in `PKT[32..]`.
   - Whenever releasing `SCL` high (`SCL=Z`), checks `P1` and waits until `P1 == 1` before timing the SCL-high phase (supporting target clock stretching without losing timing accuracy, re-anchoring `SYNCDL` after stretch).
   - Issues STOP (`SDA=0, +Q, SCL=Z, +Q, SDA=Z`), writes `PKT[4]=0`, and executes `HALT`.
4. Verified on `tt_um_chronos` in simulation at 60 MHz against an external open-drain I2C target device with pull-ups for:
   - 400 kHz (`QUARTER_CYCLES=38`): multi-byte write followed by repeated-START multi-byte read, verifying exact bit timing, received bytes, and `PKT[4]==0`;
   - 100 kHz (`QUARTER_CYCLES=150`): write + read transaction including target clock stretching, verifying exact 100 kHz period and data integrity;
   - NACK handling: addressing a non-existent target address yields STOP and `PKT[4]==1`.
