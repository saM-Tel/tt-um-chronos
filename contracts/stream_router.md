Shared dual-port 512x16 packet SRAM wrapper with round-robin Port B arbiter across four lanes, inter-lane explicit SEND and background hardware FIFO pipe routing, and trigger distribution.

```verilog
module stream_router (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        host_pkt_en,
    input  wire        host_pkt_we,
    input  wire [8:0]  host_pkt_addr,
    input  wire [15:0] host_pkt_wdata,
    output wire [15:0] host_pkt_rdata,
    input  wire [3:0]  lane_pkt_req,
    input  wire [3:0]  lane_pkt_we,
    input  wire [35:0] lane_pkt_addr,
    input  wire [63:0] lane_pkt_wdata,
    output wire [3:0]  lane_pkt_ack,
    output wire [15:0] lane_pkt_rdata,
    input  wire [7:0]  pipe_dst,
    input  wire [3:0]  pipe_rx_en,
    input  wire [3:0]  pipe_tx_en,
    input  wire [3:0]  lane_rx_empty,
    input  wire [63:0] lane_rx_head,
    input  wire [3:0]  lane_tx_full,
    input  wire [3:0]  lane_send_req,
    input  wire [7:0]  lane_send_dst,
    input  wire [63:0] lane_send_data,
    output wire [3:0]  lane_send_ack,
    output wire [3:0]  lane_rx_pipe_pop,
    output wire [3:0]  lane_tx_ext_push,
    output wire [63:0] lane_tx_ext_data,
    input  wire [3:0]  host_trig_force,
    input  wire [3:0]  lane_trig_req,
    input  wire [7:0]  lane_trig_dst,
    output wire [3:0]  lane_trig_set
);
```

| Port | Dir | Width | Meaning |
|---|---|---|---|
| `clk`, `rst_n` | in | 1 | System clock and synchronous active-low reset |
| `host_pkt_*` | in/out | 1/1/9/16/16 | Dedicated Port A access to shared 512x16 SRAM (`en`, `we`, `addr`, `wdata`, `rdata`) |
| `lane_pkt_req`, `we` | in | 4 | Per-lane Port B Packet SRAM request and write enable |
| `lane_pkt_addr` | in | 36 | Flattened 4x9-bit lane addresses (`lane L` = `[L*9 +: 9]`) |
| `lane_pkt_wdata` | in | 64 | Flattened 4x16-bit lane write data (`lane L` = `[L*16 +: 16]`) |
| `lane_pkt_ack` | out | 4 | 1-cycle ack to granted lane (same cycle for write, next cycle for read) |
| `lane_pkt_rdata` | out | 16 | Shared Port B SRAM read output, valid on the cycle `lane_pkt_ack[w]` asserts for a read |
| `pipe_dst` | in | 8 | 2-bit destination lane index per source lane (`src L` = `[L*2 +: 2]`) |
| `pipe_rx_en`, `pipe_tx_en` | in | 4 | Per-lane background pipe RX-source and TX-destination enables |
| `lane_rx_empty`, `lane_tx_full` | in | 4 | Live FIFO status of each lane |
| `lane_rx_head` | in | 64 | Flattened 4x16-bit head word of each lane's RX FIFO |
| `lane_send_req`, `dst`, `data` | in | 4/8/64 | Explicit `SEND` requests from lanes (2-bit target, 16-bit data per lane) |
| `lane_send_ack` | out | 4 | Combinational 1-cycle grant to explicit `SEND` requesters |
| `lane_rx_pipe_pop` | out | 4 | Combinational 1-cycle pop from source lane RX FIFO on background pipe transfer |
| `lane_tx_ext_push`, `data` | out | 4/64 | Combinational 1-cycle push and data into each destination lane's TX FIFO |
| `host_trig_force` | in | 4 | 1-cycle host trigger pulses for lanes `0..3` |
| `lane_trig_req`, `dst` | in | 4/8 | Per-lane `TRIG` request pulses and 2-bit target lane indices |
| `lane_trig_set` | out | 4 | Combinational 1-cycle trigger set pulse for each destination lane |

## Promises

1. Instantiates `RM_IHPSG13_2P_512x16_c2_bm_bist` with `A_CLK = clk`, `B_CLK = clk`, `A_DLY = 1'b1`, `B_DLY = 1'b1`, `A_BM = 16'hFFFF`, `B_BM = 16'hFFFF`, and all `A_BIST_*` and `B_BIST_*` inputs tied to `0`.
2. Port A connects directly to `host_pkt_*`: `A_MEN = host_pkt_en`, `A_WEN = host_pkt_we`, `A_REN = ~host_pkt_we`, `A_ADDR = host_pkt_addr`, `A_DIN = host_pkt_wdata`, `host_pkt_rdata = A_DOUT`. Host writes commit on the rising edge; host reads appear on `host_pkt_rdata` after the rising edge.
3. Port B round-robin arbiter resets `rr_ptr <= 2'd0` and `rd_pending <= 1'b0` on `!rst_n`. On any cycle with `rd_pending == 1`, `lane_pkt_ack` equals the 1-hot mask `4'b0001 << rd_lane` (with `lane_pkt_rdata = B_DOUT`), `B_MEN = 0`, no new Port B grant occurs on that cycle, and `rd_pending <= 1'b0` at the rising edge.
4. On any cycle with `rd_pending == 0` and `lane_pkt_req != 4'b0000`, the arbiter selects the first requesting lane `w` in order `(rr_ptr, rr_ptr+1, rr_ptr+2, rr_ptr+3)` (modulo 4), drives `B_MEN = 1`, `B_ADDR = lane_pkt_addr[w*9 +: 9]`, `B_DIN = lane_pkt_wdata[w*16 +: 16]`, `B_WEN = lane_pkt_we[w]`, `B_REN = ~lane_pkt_we[w]`, and updates `rr_ptr <= w + 2'd1` at the rising edge:
   - Write (`lane_pkt_we[w] == 1`): `lane_pkt_ack` asserts combinationally as `4'b0001 << w` on the same cycle; `rd_pending` stays `0`.
   - Read (`lane_pkt_we[w] == 0`): `lane_pkt_ack == 4'b0000` on this grant cycle, and at the rising edge `rd_pending <= 1'b1`, `rd_lane <= w`, so `lane_pkt_ack[w]` asserts for 1 cycle on the immediately following cycle alongside `B_DOUT`.
5. Inter-lane streaming is purely combinational per cycle:
   - Explicit `SEND` requests are evaluated first in lane order `src = 0, 1, 2, 3`. For each `src` with `lane_send_req[src] == 1`, let `d = lane_send_dst[src*2 +: 2]`: if `!lane_tx_full[d]` and no earlier source already claimed destination `d` on this cycle, claim `d` (`lane_send_ack[src] = 1`, `lane_tx_ext_push[d] = 1`, `lane_tx_ext_data[d*16 +: 16] = lane_send_data[src*16 +: 16]`).
   - Background pipes are evaluated next in lane order `src = 0, 1, 2, 3`. For each `src` with `pipe_rx_en[src] && !lane_rx_empty[src]`, let `d = pipe_dst[src*2 +: 2]`: if `pipe_tx_en[d] && !lane_tx_full[d]` and destination `d` has not been claimed on this cycle, claim `d` (`lane_rx_pipe_pop[src] = 1`, `lane_tx_ext_push[d] = 1`, `lane_tx_ext_data[d*16 +: 16] = lane_rx_head[src*16 +: 16]`).
   - Multiple independent transfers to distinct destinations `d` succeed concurrently in the same clock cycle.
6. Trigger distribution is purely combinational: for each lane `d` in `0..3`, `lane_trig_set[d] = host_trig_force[d]` OR (any lane `s` in `0..3` has `lane_trig_req[s] == 1 && lane_trig_dst[s*2 +: 2] == d`).
7. On the cycle immediately following synchronous reset (`!rst_n`) with `lane_pkt_req == 4'b0000`, `lane_pkt_ack == 4'b0000`.
