Chronos-16 firmware (`fw/swd.s`) implementing an ARM Serial Wire Debug (SWD) host controller on `tt_um_chronos` Lane 0 at 60 MHz using exact deadline timing, bidirectional `SWDIO` turnaround, line-reset/JTAG-to-SWD switching, DP/AP reads and writes, ACK decoding, and parity verification.

```text
File:       fw/swd.s (Chronos-16 assembly, <= 512 words, assembled via sw/assembler.py)
Target:     tt_um_chronos at 60 MHz, Lane 0 (start_pc = 0)
Pin Map:    CSR 0 (PIN_MAP) = 0x3210
            P0 = uio[0] = SWDIO (bidirectional: push-pull during host TX, Hi-Z during turnaround & target RX)
            P1 = uio[1] = SWCLK (push-pull output, idles low 0)
```

| Shared Packet SRAM Address | Direction | Meaning |
|---|---|---|
| `PKT[0]` | Host -> FW | `HALF_PERIOD`: SWCLK half-period in 60 MHz clock cycles (`>= 20`, e.g., `30` = 1.0 MHz SWCLK) |
| `PKT[1]` | Host -> FW | `CMD_FLAGS`: `[0]=DO_RESET_SWITCH`, `[1]=IS_READ` (`1`=Read, `0`=Write), `[2]=APnDP`, `[4:3]=ADDR[3:2]` |
| `PKT[2]` | Host -> FW | `WDATA_LO`: bits `[15:0]` of 32-bit write payload (ignored on read) |
| `PKT[3]` | Host -> FW | `WDATA_HI`: bits `[31:16]` of 32-bit write payload (ignored on read) |
| `PKT[4]` | FW -> Host | `STATUS`: `{12'd0, PARITY_ERR[0], ACK[2:0]}` (`ACK`: `0b001`=OK, `0b010`=WAIT, `0b100`=FAULT) |
| `PKT[5]` | FW -> Host | `RDATA_LO`: bits `[15:0]` of 32-bit read data (`0` if write or `ACK != 0b001`) |
| `PKT[6]` | FW -> Host | `RDATA_HI`: bits `[31:16]` of 32-bit read data (`0` if write or `ACK != 0b001`) |

## Promises

1. **Assembly & Loading**: `fw/swd.s` assembles cleanly via `sw/assembler.assemble()` to `<= 512` 16-bit instruction words with no errors. Host writes `PKT[0..3]` (and guard word `PKT[7] = 0` so trailing SPI read prefetch never hits uninitialized SRAM), loads Lane 0 IMEM at `PC=0` via `sw/loader.ChronosDriver`, and starts Lane 0 (`start_lanes(0x1)`).
2. **Pin & Deadline Timing**: Lane 0 sets `PIN_MAP = 0x3210`, drives `SWCLK` (`uio[1]`, `uio_oe[1] = 1`) idle low (`0`), and generates every `SWCLK` half-period using hardware deadlines (`SYNCDL`/`ADDDL`/`PIN.AT`) spaced by exactly `HALF_PERIOD` cycles (full period `2 * HALF_PERIOD` cycles, zero cumulative drift, `LATE == 0`). Host updates or releases `SWDIO` (`uio[0]`) during the `SWCLK == 0` phase before each rising edge.
3. **Line Reset & JTAG-to-SWD Switch**: When `CMD_FLAGS[0] == 1`, before sending the request packet, firmware drives `SWDIO = 1` (`uio_oe[0] = 1`) for at least 50 `SWCLK` rising edges (56 recommended), shifts the 16-bit JTAG-to-SWD sequence `0xE79E` LSB-first, drives `SWDIO = 1` for at least 50 more `SWCLK` rising edges, and drives `SWDIO = 0` for at least 2 idle `SWCLK` rising edges. When `CMD_FLAGS[0] == 0`, this sequence is omitted.
4. **SWD Request Packet & Turnaround**: Firmware drives the 8-bit SWD request LSB-first on `SWDIO` (`uio_oe[0] = 1`): `{Park=1, Stop=0, Parity, A[3], A[2], RnW, APnDP, Start=1}` where `Parity = APnDP ^ RnW ^ A[2] ^ A[3]` (even parity). Immediately after the 8th request rising edge (`Park`), while `SWCLK == 0`, firmware releases `SWDIO` to Hi-Z (`uio_oe[0] = 0`) and clocks 1 turnaround `SWCLK` cycle.
5. **Target ACK Sampling & Non-OK Handling**: On an SWD target that updates `SWDIO` on each `SWCLK` rising edge (driving `ACK[0]` after the turnaround rising edge, `ACK[1]` after the next rising edge, `ACK[2]` after the following rising edge), firmware samples `SWDIO` at the end of each `SWCLK == 0` phase just before the following rising edge to capture `ACK[2:0]` LSB-first. If `ACK != 0b001` (e.g., `WAIT = 0b010` or `FAULT = 0b100`), firmware clocks 1 turnaround cycle (`uio_oe[0] = 0`), reclaims `SWDIO = 0` (`uio_oe[0] = 1`), clocks 8 idle low `SWCLK` cycles, writes `PKT[4] = ACK`, `PKT[5] = 0`, `PKT[6] = 0`, leaves `SWCLK = 0`, and executes `HALT`.
6. **SWD Read Transaction (`IS_READ == 1, ACK == 0b001`)**: Keeping `SWDIO` Hi-Z (`uio_oe[0] = 0`), firmware clocks 33 more `SWCLK` cycles to sample 32-bit `RDATA` LSB-first followed by 1 target parity bit `RPARITY` (each bit driven by the target after the preceding rising edge and sampled before the next rising edge). Firmware then clocks 1 turnaround cycle (`uio_oe[0] = 0`), reclaims `SWDIO = 0` (`uio_oe[0] = 1`), clocks 8 trailing idle `0` cycles, checks even parity of `RDATA[31:0]` against `RPARITY` (setting `STATUS[3] = 1` on mismatch, `0` on match), writes `PKT[4] = {12'd0, PARITY_ERR, 3'b001}`, `PKT[5] = RDATA[15:0]`, `PKT[6] = RDATA[31:16]`, leaves `SWCLK = 0`, and executes `HALT`.
7. **SWD Write Transaction (`IS_READ == 0, ACK == 0b001`)**: After the 3rd ACK rising edge, firmware clocks 1 turnaround cycle (`uio_oe[0] = 0`), reclaims `SWDIO` (`uio_oe[0] = 1`), drives 32-bit `{WDATA_HI, WDATA_LO}` LSB-first followed by 1 even-parity bit `WPARITY` across 33 `SWCLK` rising edges, drives `SWDIO = 0` for 8 trailing idle `SWCLK` cycles, writes `PKT[4] = 16'h0001`, `PKT[5] = 0`, `PKT[6] = 0`, leaves `SWCLK = 0`, and executes `HALT`.
