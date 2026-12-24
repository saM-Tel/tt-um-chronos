Single Chronos protocol lane integrating `lane_core`, `lane_phy`, and a dedicated `RM_IHPSG13_1P_512x16_c2_bm_bist` 512x16 instruction SRAM with host IMEM/CSR muxing and PHY pin override.

```verilog
module lane (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        soft_rst,
    input  wire        run_en,
    input  wire        host_pc_wr,
    input  wire [8:0]  host_pc_wdata,
    output wire [8:0]  pc_out,
    output wire        halted_pulse,
    output wire        sw_irq_pulse,
    input  wire        host_imem_en,
    input  wire        host_imem_we,
    input  wire [8:0]  host_imem_addr,
    input  wire [15:0] host_imem_wdata,
    output wire [15:0] host_imem_rdata,
    input  wire        host_csr_rd,
    input  wire        host_csr_wr,
    input  wire [3:0]  host_csr_addr,
    input  wire [15:0] host_csr_wdata,
    output wire [15:0] host_csr_rdata,
    input  wire [15:0] time_now,
    input  wire [3:0]  pin_in,
    output wire [15:0] pin_map,
    output wire [3:0]  pin_out,
    output wire [3:0]  pin_oe,
    output wire        tx_busy,
    output wire        tx_full,
    output wire        rx_empty,
    output wire        pipe_tx_en,
    output wire        pipe_rx_en,
    output wire [15:0] rx_head,
    input  wire        rx_pipe_pop,
    input  wire        tx_ext_push,
    input  wire [15:0] tx_ext_data,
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
| `run_en`, `host_pc_wr`, `host_pc_wdata` | in | 1/1/9 | Run control and halted PC load from `host_if` |
| `pc_out`, `halted_pulse`, `sw_irq_pulse` | out | 9/1/1 | Current PC and 1-cycle halt / software-IRQ pulses |
| `host_imem_*` | in/out | 1/1/9/16/16 | Host SPI instruction SRAM access (active only when `!run_en`) |
| `host_csr_*` | in/out | 1/1/4/16/16 | Host SPI CSR access across all 16 CSRs (`0..15`) |
| `time_now` | in | 16 | Global cycle counter `TIME[15:0]` |
| `pin_in`, `pin_map`, `pin_out`, `pin_oe` | in/out | 4/16/4/4 | Logical pins `{P3..P0}` to/from `pin_matrix` |
| `tx_busy`, `tx_full`, `rx_empty` | out | 1 | Live PHY status flags (`phy_status[0]`, `[1]`, `[3]`) |
| `pipe_tx_en`, `pipe_rx_en`, `rx_head`, `rx_pipe_pop`, `tx_ext_push`, `tx_ext_data` | out/in | various | Inter-lane hardware pipe connections to `stream_router` |
| `pkt_*`, `send_*`, `trig_*` | out/in | various | Shared Packet SRAM Port B, explicit `SEND`, and `TRIG` interfaces to `stream_router` |

## Promises

1. Instantiates `lane_core`, `lane_phy`, and `RM_IHPSG13_1P_512x16_c2_bm_bist` with `A_CLK = clk`, `A_DLY = 1'b1`, `A_BM = 16'hFFFF`, and all `A_BIST_*` tied to `0`.
2. Instruction SRAM Port A muxing:
   - When `run_en == 1`: `A_MEN = core_imem_ren`, `A_REN = core_imem_ren`, `A_WEN = 1'b0`, `A_ADDR = core_imem_addr`, `A_DIN = 16'd0`.
   - When `run_en == 0`: `A_MEN = host_imem_en`, `A_WEN = host_imem_we`, `A_REN = ~host_imem_we`, `A_ADDR = host_imem_addr`, `A_DIN = host_imem_wdata`.
   - `host_imem_rdata = A_DOUT`, and `lane_core.imem_dout = A_DOUT`.
3. Host CSR muxing:
   - `host_csr_rdata` selects `core_csr_rdata` when `host_csr_addr` is `0, 1, 2, 14, 15`, and `phy_host_csr_rdata` when `host_csr_addr` is `3..13`.
   - `host_csr_wr`, `host_csr_rd`, `host_csr_addr`, `host_csr_wdata` connect directly to both `lane_core` (for `0, 1, 2, 14, 15`) and `lane_phy` (for `3..13`).
4. Pin override resolution:
   - `pin_out[0] = phy_p0_drv ? phy_p0_val : gpio_out[0]`; `pin_oe[0] = phy_p0_drv ? phy_p0_oe : gpio_oe[0]`.
   - `pin_out[1] = phy_p1_drv ? phy_p1_val : gpio_out[1]`; `pin_oe[1] = phy_p1_drv ? phy_p1_oe : gpio_oe[1]`.
   - `pin_out[3:2] = gpio_out[3:2]`; `pin_oe[3:2] = gpio_oe[3:2]`.
   - `lane_phy.idle_p0` connects to `lane_core.gpio_out[0]`.
5. Status wiring: `tx_busy = phy_status[0]`, `tx_full = phy_status[1]`, `rx_empty = phy_status[3]`; `lane_core.pin_rise`/`pin_fall`, `phy_csr_*`, `crc_step_*`, `phy_status`, `late_flag`, and `phy_clr_late` connect 1-to-1 between `lane_core` and `lane_phy`.
6. End-to-end integration: loading a small program into IMEM while `run_en == 0`, setting `run_en == 1`, executing deadline-timed `PIN.AT` and `PHY` TX/RX with hardware CRC and `HALT`, produces exact expected `pin_out`/`pin_oe`, `halted_pulse`, and readable CSR/RX_FIFO results, and `soft_rst == 1` resets core/PHY state while preserving IMEM contents.
