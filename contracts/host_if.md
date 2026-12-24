SPI Mode 0 host control and burst data interface with global control/status registers, IRQ aggregation, Packet SRAM Port A bridge, halted-lane IMEM bridge, and live lane CSR bridge.

```verilog
module host_if (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        cs_n_s,
    input  wire        sck_s,
    input  wire        mosi_s,
    output reg         miso_o,
    output wire        irq_o,
    output reg  [3:0]  lane_run,
    output reg  [3:0]  lane_soft_rst,
    output reg  [7:0]  pipe_dst,
    output reg  [7:0]  loopback_en,
    output reg         time_wr_en,
    output reg  [15:0] time_wr_data,
    output reg  [3:0]  host_trig_force,
    input  wire [3:0]  lane_halt_pulse,
    input  wire [3:0]  lane_sw_irq,
    input  wire [3:0]  lane_tx_busy,
    input  wire [3:0]  lane_rx_empty,
    input  wire [35:0] lane_pc_in,
    input  wire [15:0] time_now,
    input  wire [15:0] pin_live,
    output reg  [3:0]  lane_pc_wr,
    output reg  [8:0]  lane_pc_wdata,
    output reg         host_pkt_en,
    output reg         host_pkt_we,
    output reg  [8:0]  host_pkt_addr,
    output reg  [15:0] host_pkt_wdata,
    input  wire [15:0] host_pkt_rdata,
    output reg  [3:0]  host_imem_en,
    output reg         host_imem_we,
    output reg  [8:0]  host_imem_addr,
    output reg  [15:0] host_imem_wdata,
    input  wire [63:0] host_imem_rdata,
    output reg  [3:0]  host_csr_rd,
    output reg  [3:0]  host_csr_wr,
    output reg  [3:0]  host_csr_addr,
    output reg  [15:0] host_csr_wdata,
    input  wire [63:0] host_csr_rdata
);
```

| Port | Dir | Width | Meaning |
|---|---|---|---|
| `clk`, `rst_n` | in | 1 | System clock and synchronous active-low reset |
| `cs_n_s`, `sck_s`, `mosi_s` | in | 1 | Already 2-FF synchronized SPI inputs (`cs_n_s` resets to `1`) |
| `miso_o`, `irq_o` | out | 1 | SPI MISO (`uo_out[0]`) and active-high interrupt (`uo_out[1]`) |
| `lane_run`, `lane_soft_rst` | out | 4 | Per-lane run levels and 1-cycle synchronous soft-reset pulses |
| `pipe_dst`, `loopback_en` | out | 8 | Global `PIPE_CFG` fields (`[7:0]` pipe dsts, `[15:8]` loopback) |
| `time_wr_en`, `time_wr_data` | out | 1/16 | 1-cycle write strobe and data for global `TIME` counter |
| `host_trig_force` | out | 4 | 1-cycle trigger force pulses for lanes `0..3` |
| `lane_halt_pulse`, `lane_sw_irq` | in | 4 | 1-cycle pulses from lanes executing `HALT` or raising software IRQ |
| `lane_tx_busy`, `lane_rx_empty` | in | 4 | Live lane PHY status bits |
| `lane_pc_in` | in | 36 | Flattened 4x9-bit current PC of lanes `0..3` |
| `time_now`, `pin_live` | in | 16 | Live global `TIME` and `PIN_IN[15:0]` |
| `lane_pc_wr`, `lane_pc_wdata` | out | 4/9 | 1-cycle PC write strobe (only when `!lane_run[L]`) and value |
| `host_pkt_*` | out/in | 1/1/9/16/16 | 1-cycle Port A Packet SRAM request and 1-cycle delayed read data |
| `host_imem_*` | out/in | 4/1/9/16/64 | 1-cycle halted-lane IMEM request (`host_imem_rdata` is 4x16b) |
| `host_csr_*` | out/in | 4/4/4/16/64 | 1-cycle lane CSR read/write strobes and combinational read data |

## Promises

1. On `!rst_n`, all outputs and internal registers reset to `0`, except internal edge-history `cs_n_prev <= 1'b1` (`sck_prev <= 1'b0`). Single-cycle strobes (`lane_soft_rst`, `time_wr_en`, `host_trig_force`, `lane_pc_wr`, `host_pkt_en`, `host_imem_en`, `host_csr_rd`, `host_csr_wr`) default to `0` every cycle unless explicitly asserted for one cycle by a completed SPI word/prefetch.
2. Edge detection: `cs_fall = ~cs_n_s & cs_n_prev`, `sck_rise = ~cs_n_s & sck_s & ~sck_prev`, `sck_fall = ~cs_n_s & ~sck_s & sck_prev`. When `cs_n_s == 1`, `bit_cnt <= 0`, `word_idx <= 0`, `miso_o <= 0`.
3. On `cs_fall`: loads `tx_shift <= {8'hC1, halted_inst[3:0], lane_run[3:0]}` and sets `miso_o <= 1'b1` (MSB of `8'hC1`).
4. SPI 16-bit word framing (`word_idx` saturates at `2`: `0 -> 1 -> 2 -> 2`):
   - On `sck_rise`: `rx_shift <= {rx_shift[14:0], mosi_s}`; `bit_cnt <= bit_cnt + 4'd1` (wraps `15 -> 0`).
   - At `bit_cnt == 15` on `sck_rise` with `rx_word = {rx_shift[14:0], mosi_s}`:
     - `word_idx <= (word_idx == 2'd2) ? 2'd2 : (word_idx + 2'd1)`.
     - If `word_idx == 0`: latches `cmd_wr <= rx_word[15]`, `cmd_reg <= rx_word[14:12]`, `cur_addr <= rx_word[11:0]`. If `rx_word[15] == 0` (READ), triggers a read of `(rx_word[14:12], rx_word[11:0])`.
     - If `word_idx >= 1` and `cmd_wr == 1` (WRITE): executes write of `rx_word` to `(cmd_reg, cur_addr)`, then increments `cur_addr` (region `0`: `[3:0]+1`; region `1`: `[3:0]+1` keeping `[11:10]` unless `[3:0]==12` or `13`; regions `2, 4..7`: `[8:0]+1`).
   - At `bit_cnt == 7` on `sck_rise` while `word_idx == 2 && !cmd_wr`: unless `cmd_reg == 3'd1 && cur_addr[3:0] == 4'd13` (`RX_DATA`), increments `cur_addr` using the same wrap rules and triggers a prefetch read into `next_tx_word`.
   - On `sck_fall`: if `bit_cnt == 4'd0`, loads `tx_shift <= (word_idx == 2'd2 && !cmd_wr) ? next_tx_word : 16'h0000` and sets `miso_o` to that word's MSB; else shifts `tx_shift <= {tx_shift[14:0], 1'b0}` and sets `miso_o <= tx_shift[14]`.
5. Read capture:
   - Combinational sources (`REGION 0` global regs, `REGION 1` lane CSRs via `host_csr_rd[L]` + `host_csr_rdata[L*16 +: 16]`, `REGION 3` reserved -> `0`, or `REGION 4..7` when `lane_run[L] == 1` -> `0`) latch directly into `next_tx_word` on the read-trigger rising edge.
   - Synchronous SRAM sources (`REGION 2` Packet SRAM via `host_pkt_en=1, host_pkt_we=0`, or halted `REGION 4..7` IMEM via `host_imem_en[L]=1, host_imem_we=0`) assert the SRAM read strobe for 1 cycle on the trigger cycle, and capture `host_pkt_rdata` or `host_imem_rdata[L*16 +: 16]` into `next_tx_word` on the following rising clock edge.
6. Global registers (`REGION = 0`, `addr[3:0]`):
   - `0x0`: Write sets `lane_run <= rx_word[3:0]` and clears `halted_inst[L]` for every `L` where `lane_run[L]` transitions `0 -> 1`. Read returns `{~lane_rx_empty, lane_tx_busy, halted_inst, lane_run}`.
   - `0x1`: Write pulses `lane_soft_rst <= rx_word[3:0]` for 1 cycle and clears `lane_run` and `halted_inst` on those bits. Reads `0`.
   - `0x2`: `{loopback_en, pipe_dst}` R/W.
   - `0x3`: `[7:0]` R/W `irq_mask`; Read `[15:8]` returns `{~lane_rx_empty, sw_irq_sticky}`; Write `1` to `[11:8]` clears matching bits of `sw_irq_sticky`.
   - `0x4..0x7`: Read returns `{7'b0, lane_pc_in[L*9 +: 9]}`; Write when `!lane_run[L]` pulses `lane_pc_wr[L] <= 1`, `lane_pc_wdata <= rx_word[8:0]`.
   - `0x8`: Read returns `time_now`; Write pulses `time_wr_en <= 1, time_wr_data <= rx_word`.
   - `0x9`: Read `pin_live`. `0xA`: Read `16'hC405`. `0xB`: Write pulses `host_trig_force <= rx_word[3:0]`; Read `0`. `0xC..0xF`: Read `0`, writes ignored.
7. Lane halt/IRQ inputs: on any cycle where `lane_halt_pulse[L] == 1`, `lane_run[L] <= 0`, `halted_inst[L] <= 1`, and `sw_irq_sticky[L] <= 1`. On any cycle where `lane_sw_irq[L] == 1`, `sw_irq_sticky[L] <= 1` (if cleared on the same cycle by `0x3` write, incoming `lane_sw_irq`/`lane_halt_pulse` takes priority so no IRQ is lost). `irq_o = |({~lane_rx_empty, sw_irq_sticky} & irq_mask)`.
8. Writes to `REGION 3`, or to `REGION 4..7` when `lane_run[L] == 1`, do not assert `host_imem_en` or modify state.
