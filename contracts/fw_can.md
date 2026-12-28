Chronos-16 firmware (`fw/can.s`) implementing a CAN 2.0A (ISO 11898-1) 1 Mbps controller on `tt_um_chronos` Lane 0 at 60 MHz with open-drain arbitration, exact deadline bit timing, ISO 11898 5-bit stuffing/unstuffing, hardware CRC-15 (`0x4599`), and ACK handling.

```text
File:       fw/can.s (Chronos-16 assembly, <= 512 words, assembled via sw/assembler.py)
Target:     tt_um_chronos at 60 MHz, Lane 0 (start_pc = 0)
Pin Map:    CSR 0 (PIN_MAP) = 0x3210
            P0 = uio[0] = CAN wired-AND bus (open-drain: dominant 0 -> oe=1,val=0; recessive 1 -> oe=0, external pull-up to 1)
Bit Timing: 1.000 Mbps = 60 clock cycles/bit at 60 MHz; sample point at +45 cycles (75%) from bit start
CRC-15:     Hardware crc_engine: CRC_POLY = 0x00004599, STUFF_CFG = 0x1C00 (CRC_WIDTH=14 -> 15-bit, CRC_DIR=0 MSB-first), init 0
```

| Shared Packet SRAM Address | Direction | Meaning |
|---|---|---|
| `PKT[0]` | Host -> FW | `MODE`: `0` = TX Standard Data Frame, `1` = RX Standard Data Frame |
| `PKT[1]` | Host -> FW | TX `STD_ID` (`[10:0]`, 11-bit standard identifier) |
| `PKT[2]` | Host -> FW | TX `DLC` (`0..8` payload bytes) |
| `PKT[3..10]` | Host -> FW | TX `DATA[0..7]` (bytes in `[7:0]`) |
| `PKT[16]` | FW -> Host | `STATUS`: TX (`0`=OK+ACK, `1`=NACK, `2`=arbitration lost); RX (`0`=OK, `1`=CRC error, `2`=stuff error) |
| `PKT[17]` | FW -> Host | RX `STD_ID` (`[10:0]`) |
| `PKT[18]` | FW -> Host | RX `DLC` (`0..8`) |
| `PKT[19..26]` | FW -> Host | RX `DATA[0..7]` (bytes in `[7:0]`) |

## Promises

1. **Assembly & Loading**: `fw/can.s` assembles cleanly via `sw/assembler.assemble()` to `<= 512` 16-bit instruction words. Host writes mailbox inputs (plus trailing guard word `PKT[27] = 0` for clean SPI burst reads), loads Lane 0 IMEM at `PC=0` via `sw/loader.ChronosDriver`, and starts Lane 0 (`start_lanes(0x1)`).
2. **Open-Drain Bus & Exact 1 Mbps Timing**: Lane 0 sets `PIN_MAP = 0x3210`, never drives push-pull high (`uio_out[0]` is always `0` when `uio_oe[0] == 1`), uses hardware deadlines (`SYNCDL`/`ADDDL`/`PINOD.AT`/`WAITDL`, `LATE == 0`) for exact 60-cycle (`1000 ns`) bit intervals, and configures `crc_engine` with `CRC_POLY_LO = 0x4599`, `CRC_POLY_HI = 0x0000`, `STUFF_CFG = 0x1C00` (15-bit MSB-first), `CRC_LO = 0`, `CRC_HI = 0`.
3. **CAN 2.0A Standard Frame TX (`MODE == 0`)**: Transmits MSB-first: `SOF(0)`, `ID[10:0]`, `RTR(0)`, `IDE(0)`, `r0(0)`, `DLC[3:0]`, `DATA[0..DLC-1]` (all stepped through hardware `CRCSTEP`), and `CRC[14:0]` (bits `[14:0]` of `CRC_LO`), applying ISO 11898-1 5-bit same-bit stuffing across `SOF..CRC[14:0]` (inserting an opposite stuff bit after every 5 consecutive identical wire bits, including stuff bits). Stops stuffing for the unstuffed tail: `CRC_DELIM(1)`, `ACK_SLOT` (releases bus recessive and samples `P0` at the 75% sample point), `ACK_DELIM(1)`, and `EOF` (7 recessive `1` bits). Writes `PKT[16] = 0` if `ACK_SLOT` sampled dominant `0`, or `1` if sampled recessive `1` (NACK), leaves `P0` recessive, and executes `HALT`.
4. **TX Arbitration Loss Detection**: During `ID[10:0]` and `RTR`, whenever firmware transmits a recessive bit (`1`, `uio_oe[0] = 0`) and samples dominant `0` on `P0` at the 75% sample point (from another node winning arbitration), firmware immediately aborts transmission, keeps `P0` recessive (`uio_oe[0] = 0`), writes `PKT[16] = 2`, and executes `HALT`.
5. **CAN 2.0A Standard Frame RX (`MODE == 1`)**: Waits for the `SOF` falling edge (`P0 == 0` via `WAIT_EV`), anchors `DL` to the SOF edge, samples each bit at `+45` cycles (75% sample point) with 60-cycle bit spacing, performs ISO 11898-1 5-bit unstuffing across `SOF..CRC[14:0]` (setting `STATUS = 2` and aborting without driving ACK if 6 identical wire bits occur), steps unstuffed `SOF..DATA` bits through hardware `CRCSTEP`, and compares the received 15-bit CRC against `CRC_LO & 0x7FFF`. On valid CRC and valid `CRC_DELIM == 1`, firmware drives dominant `0` (`uio_oe[0] = 1`) for the full 60-cycle `ACK_SLOT`, releases recessive for `ACK_DELIM` and `EOF`, writes `PKT[16] = 0`, `PKT[17] = RX_ID`, `PKT[18] = RX_DLC`, `PKT[19..19+RX_DLC-1] = RX_DATA`, and executes `HALT`. On CRC mismatch, firmware leaves `ACK_SLOT` recessive, writes `PKT[16] = 1`, and executes `HALT`.
