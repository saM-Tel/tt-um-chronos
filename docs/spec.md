# Chronos (`tt_um_chronos`) — Deadline-Timed Programmable Protocol Emulator Specification

## 1. Overview and Top-Level Interface

1.1. The top module is `tt_um_chronos`, targeting IHP 130 nm CMOS5L on an 8x4 Tiny Tapeout allocation at a nominal clock frequency of 60 MHz (`clk`).
1.2. Exact top-level ports:
```verilog
module tt_um_chronos (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);
```
1.3. `rst_n` is an active-low synchronous reset sampled on the rising edge of `clk`. When `rst_n == 0`, all architectural registers, FIFOs, synchronizers, and control state reset to defined values (all `0` unless explicitly specified otherwise). `ena` is accepted as a Tiny Tapeout port and does not gate internal logic.
1.4. SRAM macros (`4 x RM_IHPSG13_1P_512x16_c2_bm_bist` for per-lane instruction memories and `1 x RM_IHPSG13_2P_512x16_c2_bm_bist` for the shared packet memory) have no reset and hold undefined contents after power-up; host firmware writes all used addresses before reading or running.

## 2. External Pin Allocation and Logical Pin Matrix

2.1. Fixed Host SPI Control/Data Port (SPI Mode 0: CPOL=0, CPHA=0, MSB-first):
- `ui_in[0]`: `HOST_CS_N` (active-low chip select).
- `ui_in[1]`: `HOST_SCK` (host serial clock, maximum frequency `clk / 4`, i.e., 15 MHz at 60 MHz).
- `ui_in[2]`: `HOST_MOSI` (host serial data input).
- `uo_out[0]`: `HOST_MISO` (host serial data output; drives `0` while synchronized `HOST_CS_N == 1`).
- `uo_out[1]`: `HOST_IRQ` (active-high interrupt output: `1` iff `(IRQ_STATUS & IRQ_MASK) != 8'h00`).
2.2. All 16 external input pins (`ui_in[7:0]` and `uio_in[7:0]`) pass through 2-stage rising-edge flip-flop synchronizers (`sync1 <= raw; sync2 <= sync1;`). On reset (`!rst_n`), `ui_in[0]` (`HOST_CS_N`) synchronizer stages reset to `1` (`cs_n_s1=1, cs_n_s2=1`); all other input synchronizers reset to `0`.
2.3. Logical 16-pin input bus `PIN_IN[15:0]` visible to lanes and `PIN_LIVE`:
- `PIN_IN[7:0]`: for each bit `k` in `0..7`, if `LOOPBACK_EN[k] == 0`, equals synchronized `uio_in[k]`; if `LOOPBACK_EN[k] == 1`, equals 1-cycle registered internal wired-AND bus value `loopback_val[k]` (where `loopback_val[k] <= 0` iff any lane drives pin `k` with `oe == 1` and `val == 0`, else `1`, simulating an external pull-up; resets to `8'hFF`).
- `PIN_IN[12:8]`: synchronized `ui_in[7:3]`.
- `PIN_IN[15:13]`: 1-cycle registered readback of `uo_out[4:2]` (resets to `3'b000`).
2.4. Logical 14-pin output space (`0..13`; indices `14..15` drive no external pin):
- Indices `0..7` map to bidirectional pins `uio_out[0..7]` and `uio_oe[0..7]`.
- Indices `8..13` map to dedicated outputs `uo_out[2..7]`.
2.5. Each of the 4 lanes (`L = 0..3`) maps 4 logical pins `{P3, P2, P1, P0}` using its 16-bit `PIN_MAP` register (`P0 = PIN_MAP[3:0]`, `P1 = PIN_MAP[7:4]`, `P2 = PIN_MAP[11:8]`, `P3 = PIN_MAP[15:12]`).
2.6. Multi-lane output resolution for each physical output pin `k` in `0..13`:
- A lane contributes a drive `(oe, val)` to pin `k` from any of its 4 mapped pins `Pj` (`j = 0..3`) whose `PIN_MAP` field equals `k`.
- For `uio[0..7]` (`k = 0..7`): `uio_oe[k]` is the logical OR of all `oe` contributions targeting `k`. `uio_out[k]` is `0` if any contribution targeting `k` has `oe == 1 && val == 0` (wired-AND dominant low), else `1` if any contribution has `oe == 1 && val == 1`, else `0`.
- For `uo_out[2..7]` (`k = 8..13`): `uo_out[k-6]` is `0` if any contribution targeting `k` has `oe == 1 && val == 0`, else `1` if any contribution has `oe == 1 && val == 1`, else `0`.
- All external outputs `uio_out`, `uio_oe`, `uo_out[7:2]` are driven combinationally from lane output registers (and reset to `0`).
2.7. Global 16-bit free-running cycle counter `TIME[15:0]` resets to `0` and increments by `1` (wrapping modulo 65536) on every rising edge of `clk`, unless written via Global Register `0x08` (`TIME_NOW`), in which case `TIME <= write_data` on that cycle.

## 3. Host SPI Interface (`host_if`) and Global Register Map

3.1. Host SPI operates on synchronized `cs_n_s`, `sck_s`, `mosi_s` with 1-cycle previous values `cs_n_prev`, `sck_prev` (reset: `cs_n_s=1, cs_n_prev=1, sck_s=0, sck_prev=0, mosi_s=0`).
- `cs_fall = ~cs_n_s & cs_n_prev`, `sck_rise = ~cs_n_s & sck_s & ~sck_prev`, `sck_fall = ~cs_n_s & ~sck_s & sck_prev`.
3.2. When `cs_n_s == 1`: `bit_cnt <= 4'd0`, `word_idx <= 2'd0`, `uo_out[0] <= 1'b0`.
3.3. On `cs_fall`: load `tx_shift <= {8'hC1, global_status}`, where `global_status = {lane_halted_inst[3:0], lane_run[3:0]}`, and drive `uo_out[0] <= 1'b1` (MSB of `8'hC1`).
3.4. Transactions consist of uniform 16-bit MSB-first words, tracked by a 2-bit saturating word counter `word_idx` (`0 -> 1 -> 2`, saturating at `2` for Word 2, Word 3, Word 4, ...):
- Word 0 (`word_idx == 0`): Host sends 16-bit `CMD`; chip returns `{8'hC1, global_status}` on `HOST_MISO`.
  - `CMD[15]`: `IS_WRITE` (`1` = write, `0` = read).
  - `CMD[14:12]`: `REGION`:
    - `3'd0`: Global Control & Status Registers (`CMD[3:0]` = address `0..15`, auto-increment wraps modulo 16).
    - `3'd1`: Lane CSRs (`CMD[11:10]` = lane `0..3` held constant during burst, `CMD[3:0]` = CSR `0..15` auto-increment wraps modulo 16 except CSR `12` and `13` which do not increment).
    - `3'd2`: Shared Packet SRAM Port A (`CMD[8:0]` = word address `0..511`, auto-increment wraps modulo 512).
    - `3'd3`: Reserved/unmapped (writes are ignored; reads return `16'h0000`).
    - `3'd4..3'd7`: Instruction SRAM of Lane `0..3` (`REGION - 4`, `CMD[8:0]` = word address `0..511`, auto-increment wraps modulo 512).
- On each `sck_rise`: `rx_shift <= {rx_shift[14:0], mosi_s}`; `bit_cnt` increments modulo 16 (`0..15 -> 0`).
- When `bit_cnt == 15` on `sck_rise`:
  - `word_idx` advances by `1` saturating at `2` (`word_idx <= (word_idx == 2'd2) ? 2'd2 : (word_idx + 2'd1)`).
  - If `word_idx == 0`: latch `cmd_is_write <= rx_word[15]`, `cmd_region <= rx_word[14:12]`, `cur_addr <= rx_word[11:0]` (where `rx_word = {rx_shift[14:0], mosi_s}`). If `rx_word[15] == 0` (READ), initiate a read of `(rx_word[14:12], rx_word[11:0])`; its 16-bit result is captured into `next_tx_word` within 2 `clk` cycles (before Word 1 finishes).
  - If `word_idx >= 1` and `cmd_is_write == 1` (WRITE): execute write of `rx_word` to `(cmd_region, cur_addr)`, then increment `cur_addr` according to the region wrap rules above (except `cmd_region == 3'd1` with `cur_addr[3:0] == 4'd12` or `4'd13`, which do not increment).
  - The write request is registered on this completing SCK edge. The destination lane CSR, IMEM, or Shared Packet SRAM consumes it on the following rising edge. Global host registers change on the completing edge, but lane and router logic sample their pre-edge values on that edge. If a lane and the host write the same lane CSR on one edge, the lane write wins.
- For READ (`cmd_is_write == 0`):
  - Word 1 (`word_idx == 1`) is a 16-bit turnaround word: `HOST_MOSI` is ignored and `HOST_MISO` outputs `16'h0000`.
  - Word 2 and all subsequent words (`word_idx == 2`) shift out `next_tx_word` MSB-first on `HOST_MISO` (enabling arbitrary-length burst reads). At `bit_cnt == 7` on `sck_rise` while `word_idx == 2` and `cmd_is_write == 0`, UNLESS `cmd_region == 3'd1 && cur_addr[3:0] == 4'd13` (`RX_DATA`), increment `cur_addr` according to region wrap rules and initiate a prefetch read of the new `(cmd_region, cur_addr)` into `next_tx_word` for the following 16-bit word. For `RX_DATA` (`cmd_region == 3'd1 && cur_addr[3:0] == 4'd13`), no prefetch occurs so each SPI read transaction pops exactly one word from `RX_FIFO` (subsequent words in the same transaction repeat `next_tx_word`).
  - The prefetch uses the registered read path: global read data is available on the request edge, lane CSR read data on the following edge, and Shared Packet SRAM or IMEM read data two edges later. `next_tx_word` is the captured value used by the word-2 loader.
- On `sck_fall`: if `bit_cnt == 4'd0`, load `tx_shift <= (word_idx == 2'd2 && !cmd_is_write) ? next_tx_word : 16'h0000` and drive `uo_out[0]` with that loaded word's bit 15; else shift `tx_shift <= {tx_shift[14:0], 1'b0}` and drive `uo_out[0] <= tx_shift[14]`.
3.5. Accessing Lane `L` Instruction SRAM (`REGION = 4 + L`) while `lane_run[L] == 1` ignores writes and returns `16'h0000` on reads.
3.6. Global Register Map (`REGION = 0`, addresses `0x0..0xB`; addresses `0xC..0xF` read `0`, writes ignored):
- `0x0` (`LANE_RUN`): Write `[3:0]` sets `lane_run[3:0]` atomically on the same cycle. Setting a bit from `0` to `1` clears that lane's `halted_inst` flag and starts execution at its `PC`. Setting a bit to `0` halts the lane immediately. Read returns `{rx_not_empty[3:0], tx_busy[3:0], halted_inst[3:0], lane_run[3:0]}`.
- `0x1` (`LANE_RESET`): Write `[3:0]` asserts a 1-cycle synchronous reset to the selected lane(s), clearing `R0..R3`, `DL`, `STAMP`, `FLAGS`, `SP`, `PC` (to `0`), `halted_inst`, `trig_flag`, all lane CSRs (with `DPLL_CFG <= 16'h0010`), FIFOs, and PHY state, and setting `lane_run[L] <= 0`. Instruction SRAM is preserved. Reads `0`.
- `0x2` (`PIPE_CFG`): `[1:0]=PIPE_DST[0]`, `[3:2]=PIPE_DST[1]`, `[5:4]=PIPE_DST[2]`, `[7:6]=PIPE_DST[3]`, `[15:8]=LOOPBACK_EN[7:0]`. Resets to `0`.
- `0x3` (`IRQ_CTRL`): `[7:0]` R/W `IRQ_MASK`. Read `[15:8]` returns `IRQ_STATUS[7:0]`, where `IRQ_STATUS[3:0]` are sticky per-lane software/halt IRQs (set by `IRQ`, `HALT`, or `TRIG` with `imm6[0]==1`) and `IRQ_STATUS[7:4]` are live `!rx_empty[3:0]`. Writing `1` to `[11:8]` clears sticky `IRQ_STATUS[3:0]`.
- `0x4..0x7` (`LANE0_PC..LANE3_PC`): `[8:0]` reads current `PC[8:0]` of Lane `0..3`; writable when `lane_run[L] == 0`. Upper bits read `0`.
- `0x8` (`TIME_NOW`): Read returns `TIME[15:0]`; Write sets `TIME <= data`.
- `0x9` (`PIN_LIVE`): Read-only, returns `PIN_IN[15:0]`.
- `0xA` (`CHIP_ID`): Read-only, returns `16'hC405`.
- `0xB` (`TRIG_FORCE`): Write `[3:0]` sets inter-lane trigger flags `TRIG[3:0]` for the corresponding lane(s). Reads `0`.

## 4. Per-Lane Architecture and CSR Map

4.1. Four identical lanes (`L = 0..3`) operate concurrently at 60 MHz. Each lane contains:
- Dedicated `RM_IHPSG13_1P_512x16_c2_bm_bist` instruction SRAM (512 x 16-bit instructions).
- `lane_core`: 9-bit `PC`, four 16-bit general registers `R0..R3`, 16-bit Deadline Register `DL`, 16-bit Event Timestamp `STAMP`, 4-bit `FLAGS` (`{LATE, N, C, Z}`), 2-bit stack pointer `SP` with 4 x 9-bit return stack `STACK[0..3]`, and 1-bit `trig_flag`.
- `lane_phy`: Fractional-N Edge-Sync DPLL/CDR, Programmable Symbol/Line Transducer, Programmable Bit-Stuffer/Unstuffer, 8-bit Sync-Word Matcher, 32-bit Programmable Galois CRC/LFSR (`crc_engine`), 16-bit TX/RX shift registers, and 4 x 16-bit `TX_FIFO` and `RX_FIFO`.
4.2. Per-Lane Execution Pipeline:
- When `lane_run[L]` rises `0 -> 1`, the lane enters `PREFETCH` for 1 cycle (reading `IMEM[PC]`), then enters `RUN`.
- In `RUN`, the lane executes `IMEM[PC]` in 1 cycle and simultaneously presents `pc_next` to `IMEM` so `IMEM[pc_next]` is available on the very next cycle (zero branch penalty).
- While a multi-cycle stall (`WAITDL`, `PIN.AT`, `WAIT_EV`, blocking `PUSH`/`POP`/`SEND`, or `PKT_MEM` waiting on arbiter) is active, `PC` holds and `IMEM` re-reads `PC`; on the cycle the stall condition resolves, `pc_next = PC + 1` is presented.
- If Host SPI writes a lane CSR while the lane is running and the lane also writes the same CSR on the same cycle, the lane write takes priority; for `TX_DATA`/`RX_DATA` concurrent host+lane access, lane push/pop takes priority on that cycle. On a concurrent host and lane read of `RX_DATA` (`CSR 13`), both `core_csr_rdata` and `host_csr_rdata` return the same oldest FIFO word (`rx_head`, or `16'h0000` if empty), while the FIFO performs a single pop (lane takes priority; the FIFO does not double-pop).
4.3. Per-Lane CSR Map (`CSR 0..15`, 16-bit each; all reset to `0` except `CSR 3` resets to `16'h0010`):
- `CSR 0` (`PIN_MAP`): `{P3[3:0], P2[3:0], P1[3:0], P0[3:0]}`.
- `CSR 1` (`PIN_OUT`): `[3:0]` = GPIO `{P3_val..P0_val}`, `[7:4]` = GPIO `{P3_oe..P0_oe}`, `[15:8]` = `0`.
- `CSR 2` (`PIN_STAT`): Read returns `{4'b0, fall_sticky[3:0], rise_sticky[3:0], pin_level[3:0]}` for `{P3..P0}`. Writing `1` to bits `[7:4]` clears `rise_sticky[3:0]`; writing `1` to bits `[11:8]` clears `fall_sticky[3:0]`. (Edge detectors compare `pin_level[j]` against 1-cycle delayed `pin_prev[j]`.)
- `CSR 3` (`DPLL_CFG`): `[15:4]` = `PERIOD[11:0]` (half-bit integer cycles, `0` treated as `1`), `[3:0]` = `FRAC[3:0]` (fractional sixteenths). Reset value: `16'h0010` (`PERIOD=1, FRAC=0`).
- `CSR 4` (`PHY_CFG`):
  - `[2:0]` `LINE_MODE`: `0`=NRZ, `1`=NRZI-0 (toggle on 0), `2`=NRZI-1 (toggle on 1), `3`=Manchester (bit 0 -> `10`, bit 1 -> `01`; inverted if `CPOL=1`), `4`=Diff-Manchester (toggle at bit start; bit 0 toggles at mid-bit, bit 1 holds at mid-bit), `5`=PWM-3slot (bit 0 -> `100`, bit 1 -> `110`, 3 ticks of `PERIOD` per bit). Values `6..7` behave as `0` (NRZ).
  - `[4:3]` `PIN_DRIVE`: `0`=Push-Pull on `P0`, `1`=Open-Drain on `P0` (`0` drives `oe=1,val=0`; `1` drives `oe=0`), `2`=Differential on `P0` (`sym`) & `P1` (`~sym`), `3`=Clocked Push-Pull (`P0`=data, `P1`=generated shift clock with `CPOL`/`CPHA`).
  - `[6:5]` `SYNC_MODE`: `0`=Free-running, `1`=Edge-reset bit-boundary CDR, `2`=Manchester mid-bit window-locked CDR, `3`=External clock on `P1` (`CPOL`/`CPHA`).
  - `[7]` `LSB_FIRST`: `1`=LSB first, `0`=MSB first.
  - `[8]` `CPOL`: Clock idle level in clocked/ext-clock modes (`PIN_DRIVE==3` or `SYNC_MODE==3`); output/input polarity inversion in NRZ/Manchester/PWM modes when neither clocked nor ext-clock.
  - `[9]` `CPHA`: `0`=sample on leading clock edge (`P1` leaving `CPOL`), shift on trailing edge; `1`=shift on leading edge, sample on trailing edge.
  - `[10]` `DUPLEX`: `1`=full-duplex (RX clocks from TX clock in `PIN_DRIVE==3` or from `P1` in `SYNC_MODE==3`, reading `P2` while TX drives `P0`).
  - `[11]` `AUTO_CRC_TX`: `1`=each logical unstuffed TX bit steps `crc_engine`.
  - `[12]` `AUTO_CRC_RX`: `1`=each logical unstuffed RX bit (while `MATCH_EN == 0`) steps `crc_engine`.
  - `[13]` `DIFF_RX`: `1`=RX monitors `(P0, P1)`: `SE0` is `(P0==0 && P1==0)`, received line symbol is `P0`.
  - `[14]` `RX_ON_P0`: `1`=single-ended PHY RX reads `P0`; `0`=reads `P2`. (Ignored if `DIFF_RX == 1`.)
  - `[15]` `FORCE_SE0`: `1`=when `PIN_DRIVE == 2`, forces `P0=0, P1=0, oe=1` (USB EOP/Reset).
- `CSR 5` (`STUFF_CFG`):
  - `[2:0]` `STUFF_LEN`: `0`=disabled; `1..7`=max consecutive run length before inserting/stripping opposite bit.
  - `[3]` `STUFF_MODE`: `0`=ones-only stuffing (USB/HDLC); `1`=same-bit stuffing (CAN).
  - `[7:4]` `WORD_BITS`: `0..15` representing `1..16` logical bits per shift word (`7` = 8 bits, `15` = 16 bits).
  - `[8]` `CRC_DIR`: `0`=MSB-first, `1`=LSB-first reflected.
  - `[13:9]` `CRC_WIDTH`: `0..31` representing CRC width `1..32` bits (feedback tap index in MSB-first mode).
  - `[14]` `MATCH_EN`: `1`=enable 8-bit sync matcher on RX; auto-clears to `0` on match.
  - `[15]` `RSVD` (reads `0`, writes ignored).
- `CSR 6` (`PHY_CTRL_STAT`):
  - Write: `[0]=TX_EN`, `[1]=RX_EN`, `[2]=PHY_RST` (self-clearing strobe; resets only the PHY datapath state — TX/RX DPLL counters and limits, `tx_active`, `tx_draining`, `tx_first_bit`, `tx_shift`, `tx_bit_cnt`, `tx_line_state`, `tx_run_cnt`, `tx_stuff_pend`, `rx_shift`, `rx_bit_cnt`, `rx_h0`, `dpll_locked`, `rx_prev_sym`, `rx_last_bit`, `rx_run_cnt`, `rx_skip_stuff`, `match_win` — and leaves `TX_EN`, `RX_EN`, `PIPE_TX_EN`, `PIPE_RX_EN`, the FIFOs, and sticky error flags unchanged), `[3]=TX_FLUSH` (self-clearing), `[4]=RX_FLUSH` (self-clearing), `[5]=CLR_ERR` (self-clearing, clears `SYNC_HIT, STUFF_ERR, CODE_ERR, SE0_DET, RX_OVF, LATE`), `[6]=PIPE_TX_EN`, `[7]=PIPE_RX_EN`.
  - Read: `[0]=TX_EN`, `[1]=RX_EN`, `[2]=TX_BUSY` (TX actively shifting OR `!TX_EMPTY`), `[3]=TX_FULL`, `[4]=TX_EMPTY`, `[5]=RX_EMPTY`, `[6]=RX_FULL`, `[7]=SYNC_HIT`, `[8]=STUFF_ERR`, `[9]=CODE_ERR`, `[10]=SE0_DET`, `[11]=RX_OVF`, `[12]=LATE`, `[15:13]=rx_count[2:0]`.
- `CSR 7` (`MATCH_CFG`): `[15:8]=MATCH_MASK[7:0]`, `[7:0]=MATCH_VAL[7:0]`.
- `CSR 8` (`CRC_POLY_LO`): `CRC_POLY[15:0]`.
- `CSR 9` (`CRC_POLY_HI`): `CRC_POLY[31:16]`.
- `CSR 10` (`CRC_LO`): `CRC_STATE[15:0]` (R/W).
- `CSR 11` (`CRC_HI`): `CRC_STATE[31:16]` (R/W).
- `CSR 12` (`TX_DATA`): Write pushes 16-bit word into `TX_FIFO` (ignored if full); Read returns `{13'b0, tx_count[2:0]}`.
- `CSR 13` (`RX_DATA`): Read pops and returns oldest 16-bit word from `RX_FIFO` (`0` if empty); Write pushes 16-bit word into `RX_FIFO` (ignored if full).
- `CSR 14` (`DL_REG`): `DL[15:0]` (R/W).
- `CSR 15` (`STAMP_REG`): Read returns `STAMP[15:0]`; writes ignored.

## 5. Chronos-16 Instruction Set Architecture

All instructions are 16 bits (`inst[15:12]` = primary opcode). Register specifiers `rd` and `rs` select `R0..R3`. Flags: `Z = (result == 0)`, `N = result[15]`, `C` = carry/borrow (for `SUB`/`CMP`/`SUBI`, `C = 1` when unsigned `a >= b`, i.e., no borrow). Unless stated, instructions leave `C` unchanged.

5.1. `0x0` — **ALU**: `{4'h0, rd[1:0], rs[1:0], fn[3:0], imm4[3:0]}` (all except `fn=E` update `Z, N`):
- `fn=0`: `MOV rd, rs` (`rd <= rs`)
- `fn=1`: `ADD rd, rs` (`{C, rd} <= rd + rs`)
- `fn=2`: `SUB rd, rs` (`{C, rd} <= {1'b0, rd} + {1'b0, ~rs} + 17'd1`)
- `fn=3`: `AND rd, rs` (`rd <= rd & rs`)
- `fn=4`: `OR  rd, rs` (`rd <= rd | rs`)
- `fn=5`: `XOR rd, rs` (`rd <= rd ^ rs`)
- `fn=6`: `NOT rd, rs` (`rd <= ~rs`)
- `fn=7`: `CMP rd, rs` (same as `SUB`, updates `Z, C, N` only; `rd` unchanged)
- `fn=8`: `SHL rd, imm4` (shift amount `sh = (imm4 == 4'd0) ? rs[3:0] : imm4`; shifts `rd` left by `sh`, filling with `0`; if `sh > 0`, `C <= rd[16 - sh]`; if `sh == 0`, `rd` and `C` are unchanged, `Z, N` updated from `rd`)
- `fn=9`: `SHR rd, imm4` (shift amount `sh = (imm4 == 4'd0) ? rs[3:0] : imm4`; logical right shift of `rd` by `sh`, filling with `0`; if `sh > 0`, `C <= rd[sh - 1]`; if `sh == 0`, `rd` and `C` are unchanged, `Z, N` updated from `rd`)
- `fn=A`: `ADDI rd, imm4` (`{C, rd} <= rd + {12'b0, imm4}`)
- `fn=B`: `SUBI rd, imm4` (`{C, rd} <= {1'b0, rd} + {1'b0, ~{12'b0, imm4}} + 17'd1`)
- `fn=C`: `ANDI rd, imm4` (`rd <= rd & {12'b0, imm4}`)
- `fn=D`: `ORI  rd, imm4` (`rd <= rd | {12'b0, imm4}`)
- `fn=E`: `CRCSTEP rs` (manually steps `crc_engine` by 1 bit using `rs[0]`; `rd` and flags unchanged)
- `fn=F`: `SWP rd, rs` (if `imm4[0] == 0`: byte-swap `rd <= {rs[7:0], rs[15:8]}`; if `imm4[0] == 1`: 16-bit bit-reverse `rd[i] <= rs[15-i]`)

5.2. `0x1` — **LDI**: `{4'h1, rd[1:0], hi[1:0], imm8[7:0]}` (all update `Z, N` from new `rd`; `hi=3` also updates `C`):
- `hi=0`: `rd <= {8'h00, imm8}`
- `hi=1`: `rd <= {imm8, rd[7:0]}`
- `hi=2`: `rd <= {8'hFF, imm8}`
- `hi=3`: `{C, rd} <= rd + {8'h00, imm8}`

5.3. `0x2` — **TIME / DL**: `{4'h2, rd[1:0], mode[1:0], imm8[7:0]}`:
- `mode=0`: `TIME rd` — `rd <= TIME[15:0]` (flags unchanged).
- `mode=1`: `SETDL` — if `imm8 == 0`: `DL <= R[rd]`; else: `DL <= TIME + {8'h00, imm8}` (flags unchanged).
- `mode=2`: `ADDDL` — if `imm8 == 0`: `DL <= DL + R[rd]`; else: `DL <= DL + {8'h00, imm8}` (flags unchanged).
- `mode=3`:
  - `rd=0`: `WAITDL` — stalls until `deadline_reached` (`diff[15] == 1'b0`, where `diff = TIME - DL`). If on the first cycle `WAITDL` executes `diff[15] == 1'b0 && diff != 16'd0` (already strictly past `DL`), sets sticky `LATE <= 1` and completes immediately.
  - `rd=1`: `SYNCDL` — `DL <= TIME` (flags unchanged).
  - `rd=2`: `SUBDL` — `R0 <= TIME - DL` (updates `Z, N`).
  - `rd=3`: `GETSTAMP` — `R0 <= STAMP` (updates `Z, N`).

5.4. `0x3` — **PIN / PIN.AT**: `{4'h3, at_dl[0], is_oe[0], pmode[1:0], mask[3:0], val[3:0]}`:
- If `at_dl == 1` and `!deadline_reached`, instruction stalls without modifying pins until `deadline_reached` is true (setting sticky `LATE <= 1` if `diff[15] == 1'b0 && diff != 16'd0` on the first cycle entered).
- Once ready (immediately if `at_dl == 0`, or on the cycle `deadline_reached` is true if `at_dl == 1`):
  - `pmode=00` (`is_oe=0`, push-pull): for each `j` in `0..3` with `mask[j]==1`, `PIN_OUT_oe[j] <= 1`, `PIN_OUT_val[j] <= val[j]`.
  - `pmode=00` (`is_oe=1`, open-drain): for each `j` in `0..3` with `mask[j]==1`, if `val[j]==0` then `PIN_OUT_oe[j] <= 1, PIN_OUT_val[j] <= 0` else `PIN_OUT_oe[j] <= 0`.
  - `pmode=01`: direct OE update: for each `j` in `0..3` with `mask[j]==1`, `PIN_OUT_oe[j] <= val[j]` (leaves `PIN_OUT_val` unchanged).
  - `pmode=10`: drive `P0` from bit 0 of register `R[val[1:0]]`: if `is_oe==0` (push-pull) `PIN_OUT_oe[0]<=1, PIN_OUT_val[0]<=R[val[1:0]][0]`; if `is_oe==1` (open-drain) `PIN_OUT_oe[0]<=~R[val[1:0]][0], PIN_OUT_val[0]<=0`. If `mask[0]==1`, shifts `R[val[1:0]]` right by 1 (`R[val[1:0]] <= {1'b0, R[val[1:0]][15:1]}`).
  - `pmode=11`: read `{P3,P2,P1,P0}` levels masked by `mask[3:0]` into `R[val[1:0]] <= {12'b0, (pin_level & mask)}` and set `Z <= ((pin_level & mask) == 0), N <= 0`.

5.5. `0x4` — **WAIT_EV**: `{4'h4, to_en[0], pol[1:0], src[3:0], opt[4:0]}`:
- Stalls until `ev_hit || (to_en && deadline_reached)` (does NOT set `LATE` on timeout):
  - `src = 0..3` (pin `P0..P3`): if `opt[0]==1` (any edge): `rise[src] || fall[src]`; else `pol=00`: `!pin_level[src]`, `pol=01`: `pin_level[src]`, `pol=10`: `rise[src]`, `pol=11`: `fall[src]`.
  - `src = 4`: `SE0` (`pin_level[0] == 0 && pin_level[1] == 0`).
  - `src = 5`: `!RX_EMPTY`.
  - `src = 6`: `!TX_FULL`.
  - `src = 7`: `!TX_BUSY`.
  - `src = 8`: `SYNC_HIT`.
  - `src = 9`: `CODE_ERR`.
  - `src = 10`: `STUFF_ERR`.
  - `src = 11`: `trig_flag == 1`; clears `trig_flag <= 0` only when waking with `ev_hit == 1` (if waking solely by deadline timeout while `trig_flag == 0`, `trig_flag` is not modified).
  - `src = 12`: `(!RX_EMPTY) || CODE_ERR || SE0_DET || STUFF_ERR`.
  - `src = 13..15`: always `1`.
- On the wake cycle: `STAMP <= TIME`; if `opt[1] == 1`, `DL <= TIME`; `Z <= (!ev_hit && to_en && deadline_reached)` (`Z=0` for event, `Z=1` for timeout).

5.6. `0x5` — **CSR_R**: `{4'h5, rd[1:0], 2'b00, csr[3:0], 4'b0000}`: `R[rd] <= CSR[csr]`, updates `Z, N`.
5.7. `0x6` — **CSR_W**: `{4'h6, rs[1:0], imm_en[0], 1'b0, csr[3:0], imm4[3:0]}`: `CSR[csr] <= imm_en ? {12'b0, imm4} : R[rs]`.
5.8. `0x7` — **PKT_MEM**: `{4'h7, is_wr[0], auto_inc[0], rd[1:0], addr_r[1:0], 6'b0}`:
- Requests Port B of shared 512x16 Packet SRAM at address `R[addr_r][8:0]`.
- Stalls until `stream_router` asserts `pkt_ack[L]` (writes ack in 1 cycle when granted; reads ack in 2 cycles with `R[rd] <= pkt_rdata`, updating `Z, N`).
- On ack, if `auto_inc == 1` (and for read, if `addr_r != rd`), `R[addr_r] <= R[addr_r] + 16'd1`.
5.9. `0x8` — **FIFO / PIPE / TRIG**: `{4'h8, fn[1:0], rd[1:0], tgt[1:0], imm6[5:0]}`:
- `fn=0`: `PUSH rd` — if `imm6[0]==1` and `TX_FULL`, stalls until `!TX_FULL`; when not full, pushes `R[rd]` into own `TX_FIFO`.
- `fn=1`: `POP rd` — if `imm6[0]==1` and `RX_EMPTY`, stalls until `!RX_EMPTY`; pops own `RX_FIFO` into `R[rd]` (`0` if empty and non-blocking), updates `Z, N`.
- `fn=2`: `TRIG tgt` — if `imm6[1]==0`, pulses `trig_out[tgt] <= 1` (sets `trig_flag` of lane `tgt`); if `imm6[0]==1`, sets this lane's `IRQ_STATUS[L] <= 1`.
- `fn=3`: `SEND tgt, rd` — requests `stream_router` to push `R[rd]` directly into lane `tgt`'s `TX_FIFO`; if `imm6[0]==1`, stalls until accepted (`send_ack[L] == 1`). If `imm6[0]==0` and not accepted on that cycle, drops the send and continues.
5.10. `0x9` — **JMP**: `{4'h9, 3'b000, addr[8:0]}` — `PC <= addr`.
5.11. `0xA` — **CALL**: `{4'hA, 3'b000, addr[8:0]}` — `STACK[SP] <= PC + 9'd1; SP <= SP + 2'd1; PC <= addr`.
5.12. `0xB` — **SYS**: `{4'hB, fn[1:0], 10'b0}`:
- `fn=0`: `RET` — `SP <= SP - 2'd1; PC <= STACK[SP - 2'd1]`.
- `fn=1`: `HALT` — advances `PC <= PC + 9'd1`, sets `halted_inst[L] <= 1`, clears `lane_run[L] <= 0`, sets `IRQ_STATUS[L] <= 1`.
- `fn=2`: `NOP`.
- `fn=3`: `IRQ` — sets `IRQ_STATUS[L] <= 1`.
5.13. `0xC` — **Bcc**: `{4'hC, cond[2:0], off9[8:0]}` — if `cond` holds, `PC <= PC + off9` (9-bit wrapping addition). Conditions: `0: Z`, `1: !Z`, `2: C`, `3: !C`, `4: N`, `5: !N`, `6: !RX_EMPTY`, `7: !TX_FULL`.
5.14. `0xD` — **DJNZ**: `{4'hD, rd[1:0], 1'b0, addr[8:0]}` — computes `next_val = R[rd] - 16'd1`, stores `R[rd] <= next_val`, updates `Z <= (next_val == 16'd0)` and `N <= next_val[15]`, and branches `PC <= addr` iff `next_val != 16'd0` (equivalently pre-decrement `R[rd] != 16'd1`); otherwise advances `PC <= PC + 9'd1`.
5.15. `0xE` — **BPIN**: `{4'hE, pin[1:0], pol[0], addr[8:0]}` — if `pin_level[pin] == pol`, `PC <= addr`.
5.16. `0xF` — **BSTAT**: `{4'hF, flag[2:0], addr[8:0]}` — branches to `addr` if: `0: LATE`, `1: SYNC_HIT`, `2: CODE_ERR`, `3: STUFF_ERR`, `4: SE0_DET`, `5: TX_BUSY`, `6: deadline_reached`, `7: trig_flag` (clears `trig_flag <= 0` if taken).

## 6. Programmable Bit-Stream PHY (`lane_phy` and `crc_engine`)

6.1. **Pin Ownership and Idle State**:
- When `TX_EN == 1` (or `PIN_DRIVE == 2 && FORCE_SE0 == 1`), `lane_phy` overrides lane `P0` (and `P1` when `PIN_DRIVE == 2` differential or `PIN_DRIVE == 3` clocked). Otherwise `P0..P3` are driven by `PIN_OUT` (`CSR 1`).
- When `TX_EN == 1` and `!tx_active` (idle between words): `P0` drives idle level `PIN_OUT_val[0]` (`oe=1` for push-pull/diff/clocked; open-drain for `PIN_DRIVE==1`: `oe = ~PIN_OUT_val[0], val = 0`); in `PIN_DRIVE==2` `P1` drives `~PIN_OUT_val[0]` (`oe=1`) unless `FORCE_SE0==1` (which forces `P0=0, P1=0, oe=1`); in `PIN_DRIVE==3` `P1` drives `CPOL` (`oe=1`). On `PHY_RST` or when TX starts a word from idle, `tx_line_state <= PIN_OUT_val[0]`.
6.2. **Independent TX and RX Half-Bit DPLLs**:
- Define effective integer period `EFF_PERIOD = (DPLL_CFG[15:4] == 12'd0) ? 12'd1 : DPLL_CFG[15:4]`, `base_limit = EFF_PERIOD - 12'd1`, and `FRAC = DPLL_CFG[3:0]`.
- Both TX (`tx_cnt, tx_frac, tx_limit, tx_phase`) and RX (`rx_cnt, rx_frac, rx_limit, rx_phase`) use identical fractional half-bit counters (reset on `PHY_RST`: `cnt<=0, frac<=0, limit<=base_limit, phase<=0`).
- At each interval wrap (`cnt == limit`): `{frac_carry, frac_acc} <= frac_acc + FRAC`; `limit <= base_limit + {11'b0, frac_carry}`; `cnt <= 0`. Otherwise `cnt <= cnt + 1`.
- `end_tick = (cnt == limit)`; `mid_tick = (cnt == (limit >> 1))`.
- Sub-phases per bit: `3` (`phase = 0, 1, 2`) when `LINE_MODE == 5` (PWM-3slot), else `2` (`phase = 0, 1`).
- In `DUPLEX == 1` with `PIN_DRIVE == 3` (Clocked SPI Controller): `P1` idles at `CPOL`. When `tx_active == 1`:
  - `CPHA == 0`: during `tx_phase == 0`, `P1 = CPOL` and `P0 = current bit`; on `tx_phase 0 -> 1` (leading edge), `P1` transitions to `~CPOL` and RX samples `P2`; on `tx_phase 1 -> 0` (trailing edge), `P1` returns to `CPOL` and TX advances to next bit.
  - `CPHA == 1`: during `tx_phase == 0`, `P1 = ~CPOL` and `P0 = current bit`; on `tx_phase 0 -> 1` (trailing edge), `P1` returns to `CPOL` and RX samples `P2`; on `tx_phase 1 -> 0`, TX advances to next bit.
- In `SYNC_MODE == 3` (External Clock on `P1`): both TX (if `TX_EN`) and RX (if `RX_EN`) advance on synchronized edges of `P1` (`leading_edge = CPOL ? fall[1] : rise[1]`, `trailing_edge = CPOL ? rise[1] : fall[1]`). `CPHA == 0` samples RX on `leading_edge` and shifts TX on `trailing_edge` (driving the first bit immediately when TX word loads); `CPHA == 1` shifts TX on `leading_edge` and samples RX on `trailing_edge`. In `SYNC_MODE == 3`, RX always samples raw NRZ (`e = rx_in`, ignoring `LINE_MODE` and `CPOL` polarity inversion).
- In `SYNC_MODE == 0` (Free-Running) and `SYNC_MODE == 1` (Edge-Reset Bit-Boundary CDR): in `SYNC_MODE == 1`, any edge on `rx_in` (`rx_in != rx_prev`) snaps `rx_phase <= 0`, `rx_limit <= base_limit`, `rx_frac <= 0`, and `rx_cnt <= (base_limit > 12'd0) ? 12'd1 : 12'd0` (where `base_limit = EFF_PERIOD - 12'd1`). Sampling occurs on `end_tick` (`rx_cnt >= rx_limit`): `LINE_MODE == 5` samples `rx_phase == 1`; `LINE_MODE == 4` latches `rx_h0 <= rx_in` on `rx_phase == 0` and emits `e = (rx_in == rx_h0)` on `rx_phase == 1`; all other `LINE_MODE` values (including `3`, since Manchester RX uses `SYNC_MODE == 2`) sample on `rx_phase == 0` (with `LINE_MODE == 3` decoded as NRZ).
- In `SYNC_MODE == 2` (Manchester Mid-Bit Window-Locked CDR): on `PHY_RST` or `!RX_EN`, `dpll_locked <= 0`. While `!dpll_locked`, the first edge on `rx_in` snaps `rx_phase <= 1`, `rx_limit <= base_limit`, `rx_frac <= 0`, `rx_cnt <= (base_limit > 12'd0) ? 12'd1 : 12'd0`, sets `dpll_locked <= 1`, and suppresses `mid_tick` on that cycle. Once `dpll_locked == 1`, any edge arriving while `(rx_phase == 0 && rx_cnt > (rx_limit >> 1)) || (rx_phase == 1 && rx_cnt <= (rx_limit >> 1))` snaps `rx_phase <= 1`, `rx_limit <= base_limit`, `rx_frac <= 0`, `rx_cnt <= (base_limit > 12'd0) ? 12'd1 : 12'd0` and suppresses `mid_tick` on that cycle. Regardless of `LINE_MODE`, `SYNC_MODE == 2` decodes Manchester on `mid_tick`: `h0` is sampled on `mid_tick` of `rx_phase == 0`; on `mid_tick` of `rx_phase == 1`, if `h0 == rx_in` sets sticky `CODE_ERR <= 1` and still emits `e = rx_in ^ CPOL`.
6.3. **TX Line Coding, Stuffing, and Shifting**:
- When `TX_EN == 1` and `!tx_active` and `!TX_EMPTY`, pops 1 word into `tx_sr`, sets `tx_bits_rem = WORD_BITS + 1`, `tx_active = 1`.
- Next logical bit `b` is `tx_sr[0]` (if `LSB_FIRST == 1`) or `tx_sr[WORD_BITS]` (if `LSB_FIRST == 0`).
- Bit-stuffing (`STUFF_LEN != 0`): tracks `tx_run_cnt`, `tx_last_bit`, and `tx_stuff_pend` (all reset to `0` on `PHY_RST`). When `tx_stuff_pend == 1`, emits stuff bit `(STUFF_MODE == 1) ? ~tx_last_bit : 1'b0` without advancing `tx_sr`, `tx_bits_rem`, or `crc_engine`, clears `tx_stuff_pend <= 0`, and sets `tx_run_cnt <= 0` (leaving `tx_last_bit` unchanged). Otherwise emits `b`, advances `tx_sr` and `tx_bits_rem`, registers a 1-cycle `tx_crc_step_en` pulse if `AUTO_CRC_TX == 1`, and updates stuffing state: for `STUFF_MODE == 0`, if `b == 1` increments `tx_run_cnt` (arming `tx_stuff_pend <= 1` and resetting `tx_run_cnt <= 0` when `tx_run_cnt + 1 >= STUFF_LEN`), else `tx_run_cnt <= 0`; for `STUFF_MODE == 1`, if `tx_run_cnt != 0 && b == tx_last_bit` increments `tx_run_cnt` (arming `tx_stuff_pend <= 1` and resetting `tx_run_cnt <= 0` when `tx_run_cnt + 1 >= STUFF_LEN`), else sets `tx_last_bit <= b` and `tx_run_cnt <= 1`.
- Line encoding of emitted bit `e`:
  - `0` (NRZ): `sym0 = sym1 = (PIN_DRIVE == 3 || SYNC_MODE == 3) ? e : (e ^ CPOL)`.
  - `1` (NRZI-0): if `e == 0`, `tx_line_state <= ~tx_line_state`; both halves output the new `tx_line_state`.
  - `2` (NRZI-1): if `e == 1`, `tx_line_state <= ~tx_line_state`; both halves output the new `tx_line_state`.
  - `3` (Manchester): `sym0 = (~e) ^ CPOL`, `sym1 = e ^ CPOL` (`CPOL=0`: bit `1` -> `0,1`, bit `0` -> `1,0`).
  - `4` (Diff-Manchester): `sym0 = ~tx_line_state`; `sym1 = (e == 0) ? tx_line_state : sym0`; `tx_line_state <= sym1`.
  - `5` (PWM-3slot): `sym0 = 1 ^ CPOL`, `sym1 = e ^ CPOL`, `sym2 = 0 ^ CPOL`.
6.4. **RX Line Decoding, Unstuffing, Sync Matching, and Shifting**:
- On `PHY_RST` or reset: `rx_prev_sym <= 1'b0`, `rx_run_cnt <= 3'd0`, `rx_last_bit <= 1'b0`, `rx_skip_stuff <= 1'b0`, `rx_bit_cnt <= 4'd0`, `match_win <= 8'h00`. RX begins running immediately on the first cycle `RX_EN == 1` (with no startup skip cycle).
- If `DIFF_RX == 1` and `RX_EN == 1` and `pin_level[0] == 0 && pin_level[1] == 0` (`se0_active`), sets sticky `SE0_DET <= 1` immediately on the first cycle (overriding `CLR_ERR` if simultaneous) and freezes the entire RX engine (no DPLL advance, no sampling, no shifting, no `rx_push_en` FIFO commit) while SE0 persists.
- Line decoding produces emitted bit `e` (subject to the `SYNC_MODE` rules in §6.2):
  - `0` (NRZ): `e = (PIN_DRIVE == 3 || SYNC_MODE == 3) ? sample : (sample ^ CPOL)`.
  - `1` (NRZI-0): `e = (sample == rx_prev_sym) ? 1'b1 : 1'b0`; `rx_prev_sym <= sample`.
  - `2` (NRZI-1): `e = (sample != rx_prev_sym) ? 1'b1 : 1'b0`; `rx_prev_sym <= sample`.
  - `3` (Manchester, under `SYNC_MODE == 2`): from `(h0, h1)`: if `h0 == h1`, sets sticky `CODE_ERR <= 1`; always emits `e = h1 ^ CPOL`.
  - `4` (Diff-Manchester, under `SYNC_MODE == 0/1`): `e = (h0 == h1) ? 1'b1 : 1'b0`.
  - `5` (PWM-3slot, under `SYNC_MODE == 0/1`): samples `rx_in` on `end_tick` of `rx_phase == 1`, `e = sample ^ CPOL`.
- Bit-unstuffing (`STUFF_LEN != 0` and `MATCH_EN == 0`): symmetric to TX (`rx_skip_stuff`, `rx_run_cnt`, `rx_last_bit`). When `rx_skip_stuff == 1`, clears `rx_skip_stuff <= 0`, expects `e == ((STUFF_MODE == 0) ? 1'b0 : ~rx_last_bit)` (setting `STUFF_ERR <= 1` if violated), resets `rx_run_cnt <= 0` without updating `rx_last_bit`, and consumes the bit without shifting into `rx_sr` or stepping CRC. Otherwise updates `rx_run_cnt`, `rx_last_bit`, and `rx_skip_stuff` using the same rule as TX (`STUFF_MODE == 0`: `e == 1` increments until `rx_run_cnt + 1 >= STUFF_LEN`, else `0`; `STUFF_MODE == 1`: `rx_run_cnt != 0 && e == rx_last_bit` increments until `rx_run_cnt + 1 >= STUFF_LEN`, else `rx_last_bit <= e, rx_run_cnt <= 1`).
- Sync-word matcher (`MATCH_EN == 1`): shifts `e` into 8-bit `match_win` (`{e, match_win[7:1]}` if `LSB_FIRST`, else `{match_win[6:0], e}`). When `((match_win_next & MATCH_MASK) == (MATCH_VAL & MATCH_MASK))`: sets `SYNC_HIT <= 1`, clears `MATCH_EN <= 0`, resets `rx_bit_cnt <= 0`, `rx_run_cnt <= 0`, and does NOT push the sync word into `RX_FIFO` or feed it into CRC.
- Normal RX shift (`MATCH_EN == 0`): registers a 1-cycle `rx_crc_step_en` pulse if `AUTO_CRC_RX == 1` (stepping `crc_engine` on the next rising edge unless overridden by manual `CRCSTEP`); updates unstuffing state; shifts `e` into `rx_sr` (`{e, rx_sr[15:1]}` when `LSB_FIRST`, else `{rx_sr[14:0], e}`). When `rx_bit_cnt == WORD_BITS`: right-aligns word (`rx_sr_next >> (4'd15 - WORD_BITS)` if `LSB_FIRST`, else `rx_sr_next & ((17'd1 << (WORD_BITS + 1)) - 17'd1)`), resets `rx_bit_cnt <= 0`, and registers a 1-cycle `rx_push_en <= !rx_flush_pulse` that pushes the word into `RX_FIFO` (or sets `RX_OVF <= 1` if full) on the following rising clock edge unless `se0_active` or `rx_flush_pulse` is asserted on that edge.
6.5. **Programmable 32-bit Galois CRC / LFSR (`crc_engine`)**:
- Single-bit step on input bit `din`:
  - If `CRC_DIR == 1` (LSB-first reflected): `fb = CRC_STATE[0] ^ din`; `CRC_STATE <= ({1'b0, CRC_STATE[31:1]}) ^ (fb ? CRC_POLY : 32'd0)`.
  - If `CRC_DIR == 0` (MSB-first): `fb = CRC_STATE[CRC_WIDTH] ^ din`; `mask = (32'hFFFFFFFF >> (5'd31 - CRC_WIDTH))`; `CRC_STATE <= (({CRC_STATE[30:0], 1'b0}) ^ (fb ? CRC_POLY : 32'd0)) & mask`.

## 7. Inter-Lane Stream Router and Shared Packet SRAM (`stream_router`)

7.1. Shared `RM_IHPSG13_2P_512x16_c2_bm_bist` Packet SRAM:
- Port A is dedicated to `host_if` (1-cycle write, 1-cycle synchronous read).
- Port B is arbitrated across lanes `0..3` using a 2-bit round-robin pointer `rr_ptr` (reset to `0`). On a cycle with no read-response pending, the highest-priority requesting lane `w` in order `(rr_ptr, rr_ptr+1, rr_ptr+2, rr_ptr+3)` is granted:
  - Write: writes SRAM on that edge, asserts `pkt_ack[w]` on the same cycle, updates `rr_ptr <= w + 2'd1`.
  - Read: reads SRAM on that edge, asserts `pkt_ack[w]` with `B_DOUT` on the following cycle, updates `rr_ptr <= w + 2'd1`.
- Host and lanes must not simultaneously read and write the exact same Packet SRAM address on the same clock edge.
7.2. Inter-Lane Streaming:
- Explicit `SEND tgt, rd` instructions from lanes take priority over background pipes for pushing into `tgt`'s `TX_FIFO` (tie-break: lowest lane index).
- Background hardware pipe: for each lane `src` in `0..3` (priority `0..3`), if `PIPE_RX_EN[src] && !rx_empty[src]`, `dst = PIPE_DST[src]` has `PIPE_TX_EN[dst] && !tx_full[dst]`, and no higher-priority transfer targets `dst` on this cycle, pops 1 word from `src`'s `RX_FIFO` and pushes it into `dst`'s `TX_FIFO` in 1 cycle.
- Inter-lane trigger pulses (`TRIG` instruction or `TRIG_FORCE` global register) set the destination lane's sticky `trig_flag <= 1`.
