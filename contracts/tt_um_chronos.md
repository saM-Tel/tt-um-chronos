Top-level Tiny Tapeout wrapper for Chronos (`tt_um_chronos`), a 60 MHz Dedicated-SRAM Quad Lane deadline-timed programmable protocol emulator connecting `host_if`, `pin_matrix`, `stream_router`, and four symmetric `lane` instances.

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

| Port | Dir | Width | Meaning |
|---|---|---|---|
| `ui_in` | in | 8 | `[0]=HOST_CS_N, [1]=HOST_SCK, [2]=HOST_MOSI, [7:3]=protocol inputs P8..P12` |
| `uo_out` | out | 8 | `[0]=HOST_MISO, [1]=HOST_IRQ, [7:2]=protocol outputs P8..P13` |
| `uio_in`, `uio_out`, `uio_oe` | in/out/out | 8 | Bidirectional protocol pins `P0..P7` (`uio_oe[k]=1` drives pin `k`) |
| `ena` | in | 1 | Tiny Tapeout design enable (accepted, does not gate internal logic) |
| `clk` | in | 1 | System clock (nominal 60 MHz) |
| `rst_n` | in | 1 | Synchronous active-low reset |

## Promises

1. Instantiates `pin_matrix`, `host_if`, `stream_router`, and four `lane` modules (`L = 0..3`), wiring all matching buses 1-to-1:
   - `uo_out = {uo_out_hi[5:0], irq_o, miso_o}`.
   - `pin_matrix.host_{cs_n,sck,mosi}_s` feed `host_if.{cs_n,sck,mosi}_s`.
   - `host_if.{loopback_en, time_wr_en, time_wr_data}` feed `pin_matrix`; `pin_matrix.{time_now, pin_live}` feed `host_if` and all four lanes (`time_now`).
   - `host_if.host_pkt_*` connects to `stream_router.host_pkt_*`; `host_if.{pipe_dst, host_trig_force}` feed `stream_router`.
   - For each lane `L` in `0..3`: connects `host_if` slices (`lane_run[L]`, `lane_soft_rst[L]`, `lane_pc_wr[L]`, `lane_pc_wdata`, `lane_pc_in[L*9 +: 9]`, `lane_halt_pulse[L]`, `lane_sw_irq[L]`, `lane_tx_busy[L]`, `lane_rx_empty[L]`, `host_imem_en[L]`, `host_imem_we`, `host_imem_addr`, `host_imem_wdata`, `host_imem_rdata[L*16 +: 16]`, `host_csr_rd[L]`, `host_csr_wr[L]`, `host_csr_addr`, `host_csr_wdata`, `host_csr_rdata[L*16 +: 16]`), `pin_matrix` slices (`lane_pin_in[L*4 +: 4]`, `lane_pin_map[L*16 +: 16]`, `lane_pin_out[L*4 +: 4]`, `lane_pin_oe[L*4 +: 4]`), and `stream_router` slices (`pkt_*`, `pipe_tx_en[L]`, `pipe_rx_en[L]`, `lane_rx_empty[L]`, `lane_rx_head[L*16 +: 16]`, `lane_rx_pipe_pop[L]`, `lane_tx_full[L]`, `lane_tx_ext_push[L]`, `lane_tx_ext_data[L*16 +: 16]`, `send_*`, `trig_*`).
2. After synchronous reset (`rst_n == 0` for at least 2 rising clock edges with `ui_in[0] == 1`), `uo_out == 8'h00`, `uio_out == 8'h00`, and `uio_oe == 8'h00`.
3. Host SPI Mode 0 protocol (`ui_in[0]=CS_N, ui_in[1]=SCK, ui_in[2]=MOSI, uo_out[0]=MISO`, 16-bit MSB-first words; Read = `[CMD16][DUMMY16][DATA0_16]...`, Write = `[CMD16][DATA0_16]...`):
   - Word 0 returns `{8'hC1, halted_inst[3:0], lane_run[3:0]}` on `uo_out[0]`.
   - Reading Global Register `0xA` (`CMD = 16'h000A`) returns `16'hC405`.
   - Burst-writing and burst-reading Shared Packet SRAM (`REGION = 2`, `CMD = 16'hA000` / `16'h2000`) returns exact written words.
4. Loading a program into Lane `L`'s instruction SRAM (`REGION = 4 + L`) while halted and starting `LANE_RUN[L] = 1` executes Chronos-16 instructions deterministically:
   - Deadline-scheduled `SETDL`/`ADDDL`/`PIN.AT` toggles external `uio_out`/`uio_oe` and `uo_out[7:2]` on exact target `TIME` cycles.
   - Executing `HALT` stops the lane, sets `halted_inst[L]`, and drives `uo_out[1]` (`HOST_IRQ`) high when `IRQ_MASK[L] == 1`.
5. Multi-lane concurrency & shared Packet SRAM:
   - A lane writing to Shared Packet SRAM via `PKT_MEM` (`op=4'h7`) produces data immediately readable by the Host via Port A (`REGION = 2`), and vice versa.
   - Two lanes running concurrently can communicate via internal `LOOPBACK_EN` (wired-AND on `uio[7:0]`) and via inter-lane `SEND` / background `PIPE` streaming (`PIPE_CFG`), with `lane_phy` shifting bytes end-to-end with hardware CRC verification.
6. All 4 lanes operate independently without cross-talk when configured on disjoint pins, and `LANE_RESET` (`Global 0x1`) resets only the selected lane(s) while preserving their instruction SRAM contents.
