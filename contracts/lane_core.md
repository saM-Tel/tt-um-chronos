16-bit deadline-scheduled protocol execution core with four general registers, 4-deep call stack, hardware deadline and event-timestamp instructions, CSR/PKT/SEND/TRIG masters, and local pin/edge control.

```verilog
module lane_core (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        soft_rst,
    input  wire        run_en,
    input  wire        host_pc_wr,
    input  wire [8:0]  host_pc_wdata,
    output reg  [8:0]  pc_out,
    output reg         halted_pulse,
    output reg         sw_irq_pulse,
    output wire        imem_ren,
    output wire [8:0]  imem_addr,
    input  wire [15:0] imem_dout,
    input  wire [15:0] time_now,
    input  wire [3:0]  pin_in,
    output reg  [15:0] pin_map,
    output reg  [3:0]  gpio_out,
    output reg  [3:0]  gpio_oe,
    output wire [3:0]  pin_rise,
    output wire [3:0]  pin_fall,
    output wire        phy_csr_rd,
    output wire        phy_csr_wr,
    output wire [3:0]  phy_csr_addr,
    output wire [15:0] phy_csr_wdata,
    input  wire [15:0] phy_csr_rdata,
    output wire        crc_step_en,
    output wire        crc_step_bit,
    input  wire [9:0]  phy_status,
    input  wire        phy_clr_late,
    output reg         late_flag,
    input  wire        host_csr_wr,
    input  wire [3:0]  host_csr_addr,
    input  wire [15:0] host_csr_wdata,
    output wire [15:0] core_csr_rdata,
    output wire        pkt_req,
    output wire        pkt_we,
    output wire [8:0]  pkt_addr,
    output wire [15:0] pkt_wdata,
    input  wire        pkt_ack,
    input  wire [15:0] pkt_rdata,
    output wire        send_req,
    output wire [1:0]  send_dst,
    output wire [15:0] send_data,
    input  wire        send_ack,
    output wire        trig_req,
    output wire [1:0]  trig_dst,
    input  wire        trig_set
);
```

| Port | Dir | Width | Meaning |
|---|---|---|---|
| `clk`, `rst_n`, `soft_rst` | in | 1 | Clock, sync active-low reset, sync active-high lane reset |
| `run_en` | in | 1 | Run enable (`1` = run, `0` = halt) |
| `host_pc_wr`, `host_pc_wdata` | in | 1/9 | Host PC load when `!run_en` |
| `pc_out` | out | 9 | Current program counter `PC[8:0]` |
| `halted_pulse`, `sw_irq_pulse` | out | 1 | 1-cycle pulses on `HALT`, and on `HALT`/`IRQ`/`TRIG(irq)` |
| `imem_ren`, `imem_addr`, `imem_dout` | out/out/in | 1/9/16 | IMEM read enable, address (`PC` in prefetch, `pc_next` in run), fetched instruction |
| `time_now` | in | 16 | Global cycle counter `TIME[15:0]` |
| `pin_in` | in | 4 | Synchronized `{P3,P2,P1,P0}` levels |
| `pin_map`, `gpio_out`, `gpio_oe` | out | 16/4/4 | `CSR 0` (`PIN_MAP`) and `CSR 1` (`PIN_OUT` val `[3:0]` and oe `[7:4]`) |
| `pin_rise`, `pin_fall` | out | 4 | Combinational 1-cycle edge pulses (`pin_in & ~pin_prev`, `~pin_in & pin_prev`) |
| `phy_csr_*` | out/in | 1/1/4/16/16 | Combinational master bus to `lane_phy` CSRs `3..13` (also used by `PUSH`/`POP`) |
| `crc_step_en`, `crc_step_bit` | out/in | 1/1 | 1-cycle manual `CRCSTEP` pulse and bit |
| `phy_status` | in | 10 | `[0]=tx_busy, [1]=tx_full, [2]=tx_empty, [3]=rx_empty, [4]=rx_full, [5]=sync_hit, [6]=stuff_err, [7]=code_err, [8]=se0_det, [9]=rx_ovf` |
| `phy_clr_late`, `late_flag` | in/out | 1/1 | Clear strobe from `CLR_ERR` and sticky missed-deadline flag |
| `host_csr_*`, `core_csr_rdata` | in/out | 1/4/16/16 | Host write/read access to core-owned CSRs (`0, 1, 2, 14, 15`) |
| `pkt_*`, `send_*`, `trig_*` | out/in | various | Packet SRAM Port B, inter-lane `SEND`, and `TRIG` interfaces (`trig_set` sets sticky `trig_flag`) |

## Promises

1. On `!rst_n || soft_rst`, all registers (`PC`, `R0..R3`, `DL`, `STAMP`, `Z`, `C`, `N`, `late_flag`, `SP`, `STACK[0..3]`, `trig_flag`, `pin_map`, `gpio_out`, `gpio_oe`, `pin_prev`, `rise_sticky`, `fall_sticky`, `state`, `stalled_prev`, `halted_pulse`, `sw_irq_pulse`) reset to `0`.
2. FSM (`0=HALT`, `1=PREFETCH`, `2=RUN`):
   - While `!run_en`: holds `HALT`, `imem_ren = 0`, `halted_pulse <= 0`, `sw_irq_pulse <= 0`; if `host_pc_wr`, `pc_out <= host_pc_wdata`.
   - When `run_en == 1` in `HALT`: enters `PREFETCH` for 1 cycle driving `imem_ren = 1, imem_addr = pc_out`, then enters `RUN`.
   - In `RUN` (while `run_en == 1`): executes `imem_dout`, computes `pc_next` (`pc_out` on stall, branch/call/ret target, or `pc_out + 9'd1`), updates `pc_out <= pc_next`, and drives `imem_ren = 1, imem_addr = pc_next` (on `HALT`, advances `pc_out <= pc_out + 9'd1`, pulses `halted_pulse <= 1`, `sw_irq_pulse <= 1`, enters `HALT` with `imem_ren = 0`).
3. Edge tracking runs every cycle: `pin_rise = pin_in & ~pin_prev`, `pin_fall = ~pin_in & pin_prev`, `pin_prev <= pin_in`; `rise_sticky <= (rise_sticky & ~clr_rise) | pin_rise`, `fall_sticky <= (fall_sticky & ~clr_fall) | pin_fall`.
4. Core CSRs (`0, 1, 2, 14, 15`): `core_csr_rdata` muxes `host_csr_addr`: `0: pin_map`, `1: {8'd0, gpio_oe, gpio_out}`, `2: {4'd0, fall_sticky, rise_sticky, pin_in}`, `14: dl`, `15: stamp`, else `16'd0`. Writes to CSR `2` clear `rise_sticky` where `wdata[7:4]==1` and `fall_sticky` where `wdata[11:8]==1`. Writes to CSR `15` (`stamp`) are ignored. On simultaneous lane and host CSR writes to the same CSR, lane write wins.
5. Deadline check: `diff = time_now - dl`, `deadline_reached = ~diff[15]`, `already_late = (~diff[15]) && (diff != 16'd0)`. On `WAITDL` or `PIN.AT` (`inst[11]==1`): if `!stalled_prev && already_late`, sets `late_flag <= 1` and completes without stalling; if `!deadline_reached`, stalls (`pc_next = pc_out`, `stalled_prev <= 1`); when `deadline_reached`, executes and clears `stalled_prev <= 0`. `phy_clr_late` or lane `CSR_W` to CSR `6` with `wdata[5]==1` clears `late_flag <= 0`.
6. Exact 16-bit instruction encodings (`inst = imem_dout`, `op = inst[15:12]`):
   - `op=4'h0` ALU `{4'h0, rd[11:10], rs[9:8], fn[7:4], imm4[3:0]}` (all except `fn=E` update `Z=(res==0), N=res[15]`): `0: MOV R[rs]`, `1: ADD {C,res}=R[rd]+R[rs]`, `2: SUB {C,res}={0,R[rd]}+{0,~R[rs]}+1`, `3: AND`, `4: OR`, `5: XOR`, `6: NOT ~R[rs]`, `7: CMP` (SUB flags only), `8: SHL` (`sh=(imm4==0)?R[rs][3:0]:imm4`; `res=R[rd]<<sh`; if `sh>0` `C<=R[rd][16-sh]` else `C` unchanged), `9: SHR` (`sh=(imm4==0)?R[rs][3:0]:imm4`; `res=R[rd]>>sh`; if `sh>0` `C<=R[rd][sh-1]` else `C` unchanged), `A: ADDI R[rd]+imm4` (sets C), `B: SUBI R[rd]-imm4` (sets C), `C: ANDI`, `D: ORI`, `E: CRCSTEP` (`crc_step_en=1, crc_step_bit=R[rs][0]`, no reg/flag change), `F: SWP` (`imm4[0]==0`: `{R[rs][7:0], R[rs][15:8]}`; `imm4[0]==1`: 16-bit bit-reverse `res[i]=R[rs][15-i]`).
   - `op=4'h1` LDI `{4'h1, rd[11:10], hi[9:8], imm8[7:0]}` (updates `Z,N`): `0: {8'h00,imm8}`, `1: {imm8,R[rd][7:0]}`, `2: {8'hFF,imm8}`, `3: {C,R[rd]}<=R[rd]+{8'h00,imm8}`.
   - `op=4'h2` TIME/DL `{4'h2, rd[11:10], mode[9:8], imm8[7:0]}`: `mode=0`: `R[rd]<=time_now`; `mode=1`: `DL <= (imm8==0) ? R[rd] : (time_now+{8'h0,imm8})`; `mode=2`: `DL <= DL + ((imm8==0) ? R[rd] : {8'h0,imm8})`; `mode=3`: `rd=0: WAITDL`, `rd=1: DL<=time_now`, `rd=2: R0<=time_now-DL` (sets `Z,N`), `rd=3: R0<=STAMP` (sets `Z,N`).
   - `op=4'h3` PIN `{4'h3, at_dl[11], is_oe[10], pmode[9:8], mask[7:4], val[3:0]}`: waits for `DL` if `at_dl==1`; then `pmode=00,is_oe=0`: for `mask[j]` set `gpio_oe[j]<=1, gpio_out[j]<=val[j]`; `pmode=00,is_oe=1`: for `mask[j]` if `val[j]==0` set `oe<=1,out<=0` else `oe<=0`; `pmode=01`: for `mask[j]` set `gpio_oe[j]<=val[j]`; `pmode=10`: drive `P0` from `R[val[1:0]][0]` (`is_oe=0`: `oe<=1,out<=bit`; `is_oe=1`: `oe<=~bit,out<=0`), and if `mask[0]` right-shift `R[val[1:0]]` by 1; `pmode=11`: `R[val[1:0]] <= {12'd0, pin_in & mask}`, `Z <= ((pin_in & mask)==0), N <= 0`.
   - `op=4'h4` WAIT_EV `{4'h4, to_en[11], pol[10:9], src[8:5], opt[4:0]}`: stalls until `ev_hit || (to_en && deadline_reached)` (never sets `late_flag`). `ev_hit`: `src=0..3`: `opt[0] ? (pin_rise[src]||pin_fall[src]) : (pol==0 ? ~pin_in[src] : pol==1 ? pin_in[src] : pol==2 ? pin_rise[src] : pin_fall[src])`; `4: (~pin_in[0] && ~pin_in[1])`; `5: ~rx_empty`; `6: ~tx_full`; `7: ~tx_busy`; `8: sync_hit`; `9: code_err`; `10: stuff_err`; `11: trig_flag` (clears `trig_flag` iff waking with `ev_hit==1`); `12: (~rx_empty)||code_err||se0_det||stuff_err`; `13..15: 1`. On wake: `STAMP <= time_now`, if `opt[1]` `DL <= time_now`, `Z <= (~ev_hit && to_en && deadline_reached)`.
   - `op=4'h5` CSR_R `{4'h5, rd[11:10], 2'b00, csr[7:4], 4'b0000}`: reads CSR `csr` (CSRs `0,1,2,14,15` locally; `3..13` via `phy_csr_rd=1, phy_csr_addr=csr`), loads `R[rd]`, updates `Z,N`.
   - `op=4'h6` CSR_W `{4'h6, rs[11:10], imm_en[9], 1'b0, csr[7:4], imm4[3:0]}`: writes `val = imm_en ? {12'd0,imm4} : R[rs]` to CSR `csr` (`0,1,2,14` locally; `3..13` via `phy_csr_wr=1, phy_csr_addr=csr, phy_csr_wdata=val`; `15` ignored).
   - `op=4'h7` PKT_MEM `{4'h7, is_wr[11], auto_inc[10], rd[9:8], addr_r[7:6], 6'b0}`: asserts `pkt_req=1, pkt_we=is_wr, pkt_addr=R[addr_r][8:0], pkt_wdata=R[rd]`, stalls until `pkt_ack==1`; on read ack `R[rd]<=pkt_rdata` (sets `Z,N`); on ack if `auto_inc && (is_wr || addr_r != rd)` increments `R[addr_r]`.
   - `op=4'h8` FIFO/PIPE/TRIG `{4'h8, fn[11:10], rd[9:8], tgt[7:6], imm6[5:0]}`: `fn=0` PUSH (stalls if `imm6[0] && tx_full`; if `!tx_full`, asserts `phy_csr_wr=1, phy_csr_addr=4'd12, phy_csr_wdata=R[rd]`); `fn=1` POP (stalls if `imm6[0] && rx_empty`; asserts `phy_csr_rd=1, phy_csr_addr=4'd13`, loads `R[rd]<=rx_empty?16'd0:phy_csr_rdata`, sets `Z,N`); `fn=2` TRIG (`trig_req=~imm6[1], trig_dst=tgt`, `sw_irq_pulse<=imm6[0]`); `fn=3` SEND (`send_req=1, send_dst=tgt, send_data=R[rd]`, stalls if `imm6[0] && !send_ack`).
   - `op=4'h9` JMP `{4'h9, 3'b0, addr[8:0]}`: `pc_next = addr`.
   - `op=4'hA` CALL `{4'hA, 3'b0, addr[8:0]}`: `STACK[SP]<=PC+9'd1, SP<=SP+2'd1, pc_next=addr`.
   - `op=4'hB` SYS `{4'hB, fn[11:10], 10'b0}`: `0: RET (SP<=SP-1, pc_next=STACK[SP-1])`, `1: HALT`, `2: NOP`, `3: IRQ (sw_irq_pulse<=1)`.
   - `op=4'hC` Bcc `{4'hC, cond[11:9], off9[8:0]}`: `0:Z, 1:!Z, 2:C, 3:!C, 4:N, 5:!N, 6:!rx_empty, 7:!tx_full`; if true `pc_next = PC + off9`.
   - `op=4'hD` DJNZ `{4'hD, rd[11:10], 1'b0, addr[8:0]}`: `next=R[rd]-1`, `R[rd]<=next`, sets `Z,N`, if `next!=0` `pc_next=addr`.
   - `op=4'hE` BPIN `{4'hE, pin[11:10], pol[9], addr[8:0]}`: if `pin_in[pin]==pol`, `pc_next=addr`.
   - `op=4'hF` BSTAT `{4'hF, flag[11:9], addr[8:0]}`: `0:late_flag, 1:sync_hit, 2:code_err, 3:stuff_err, 4:se0_det, 5:tx_busy, 6:deadline_reached, 7:trig_flag` (clears `trig_flag` if taken).
7. Sticky `trig_flag`: set to `1` on `trig_set == 1`; `trig_set` takes priority over clearing by `WAIT_EV` or `BSTAT` on the same cycle.
8. Synthesis form: the `op=4'h3` PIN `pmode=00` and `pmode=01` cases must write `gpio_oe`/`gpio_out` with explicit, unrolled assignments for each of `j = 0..3` (constant bit-selects). No module-level loop variable with dynamic bit-select writes to `gpio_oe`/`gpio_out` anywhere in the module. Behavior must be identical to Promise 6; this form is required because the synthesized netlist produced X on CSR 1 bits 7:4 (`gpio_oe`) in `lane.gates-test`.
