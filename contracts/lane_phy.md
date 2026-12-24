Programmable bit-stream PHY slice with independent fractional-N TX/RX DPLLs and edge-sync CDR, line codec (NRZ, NRZI, Manchester, Diff-Manchester, PWM-3slot), bit-stuffer/unstuffer, 8-bit sync matcher, 32-bit Galois CRC (`crc_engine`), and 4x16 TX/RX FIFOs.

```verilog
module lane_phy (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        soft_rst,
    input  wire        core_csr_rd,
    input  wire        core_csr_wr,
    input  wire [3:0]  core_csr_addr,
    input  wire [15:0] core_csr_wdata,
    output wire [15:0] core_csr_rdata,
    input  wire        host_csr_rd,
    input  wire        host_csr_wr,
    input  wire [3:0]  host_csr_addr,
    input  wire [15:0] host_csr_wdata,
    output wire [15:0] host_csr_rdata,
    input  wire        crc_step_en,
    input  wire        crc_step_bit,
    input  wire [3:0]  pin_in,
    input  wire [3:0]  pin_rise,
    input  wire [3:0]  pin_fall,
    input  wire        idle_p0,
    input  wire        late_flag,
    output wire        clr_late,
    output wire [9:0]  phy_status,
    output wire        pipe_tx_en,
    output wire        pipe_rx_en,
    output wire [15:0] rx_head,
    input  wire        rx_pipe_pop,
    input  wire        tx_ext_push,
    input  wire [15:0] tx_ext_data,
    output wire        phy_p0_drv,
    output wire        phy_p0_val,
    output wire        phy_p0_oe,
    output wire        phy_p1_drv,
    output wire        phy_p1_val,
    output wire        phy_p1_oe
);
```

| Port | Dir | Width | Meaning |
|---|---|---|---|
| `clk`, `rst_n`, `soft_rst` | in | 1 | Clock, sync active-low reset, sync active-high lane reset |
| `core_csr_*`, `host_csr_*` | in/out | 1/1/4/16/16 | Lane core and host SPI read/write buses for CSRs `3..13` (core beats host on collision) |
| `crc_step_en`, `crc_step_bit` | in | 1 | Manual 1-bit CRC step from `lane_core` `CRCSTEP` |
| `pin_in`, `pin_rise`, `pin_fall` | in | 4 | Synchronized `{P3,P2,P1,P0}` levels and 1-cycle edge pulses |
| `idle_p0`, `late_flag`, `clr_late` | in/in/out | 1 | Idle `P0` level, sticky `LATE` input for CSR 6[12], 1-cycle clear pulse on CSR 6[5] write |
| `phy_status` | out | 10 | `[0]=tx_busy, [1]=tx_full, [2]=tx_empty, [3]=rx_empty, [4]=rx_full, [5]=sync_hit, [6]=stuff_err, [7]=code_err, [8]=se0_det, [9]=rx_ovf` |
| `pipe_tx_en`, `pipe_rx_en` | out | 1 | CSR 6 bits 6 and 7 |
| `rx_head`, `rx_pipe_pop` | out/in | 16/1 | Oldest RX FIFO word (`0` if empty) and 1-cycle pipe pop |
| `tx_ext_push`, `tx_ext_data` | in | 1/16 | External push into TX FIFO from `stream_router` |
| `phy_p0_*`, `phy_p1_*` | out | 1 | PHY pin override enables, output values, and output-enables for `P0` and `P1` |

## Promises

1. Instantiates `crc_engine` with `crc_dir = stuff_cfg[8]`, `crc_width = stuff_cfg[13:9]`, `poly` (`CSR 8..9`), `state` (`CSR 10..11`), stepping on `crc_step_en` (priority over auto-CRC), TX unstuffed logical bits (`auto_crc_tx`), or RX unstuffed logical bits (`auto_crc_rx && !match_en`).
2. On `!rst_n || soft_rst`, all registers and FIFOs reset to `0`, except `CSR 3` (`DPLL_CFG`) resets to `16'h0010` (`PERIOD=1, FRAC=0`).
3. Exact CSR bit fields (`3..13`; addresses outside `3..13` read `16'd0`; both `core_csr_rdata` and `host_csr_rdata` read combinationally):
   - `CSR 3` (`DPLL_CFG`): `[15:4]=PERIOD` (`0` treated as `1`), `[3:0]=FRAC`.
   - `CSR 4` (`PHY_CFG`): `[2:0]=LINE_MODE` (`0` NRZ, `1` NRZI-0, `2` NRZI-1, `3` Manchester, `4` Diff-Manchester, `5` PWM-3slot, `6..7` as NRZ), `[4:3]=PIN_DRIVE` (`0` push-pull `P0`, `1` open-drain `P0`, `2` diff `P0/P1`, `3` clocked `P0`+SCK `P1`), `[6:5]=SYNC_MODE` (`0` free-run, `1` edge-reset CDR, `2` Manchester mid-bit CDR, `3` ext clock `P1`), `[7]=LSB_FIRST`, `[8]=CPOL`, `[9]=CPHA`, `[10]=DUPLEX`, `[11]=AUTO_CRC_TX`, `[12]=AUTO_CRC_RX`, `[13]=DIFF_RX`, `[14]=RX_ON_P0`, `[15]=FORCE_SE0`.
   - `CSR 5` (`STUFF_CFG`): `[2:0]=STUFF_LEN`, `[3]=STUFF_MODE` (`0`=ones-only, `1`=same-bit), `[7:4]=WORD_BITS` (`0..15` = `1..16` bits), `[8]=CRC_DIR`, `[13:9]=CRC_WIDTH`, `[14]=MATCH_EN` (auto-clears on sync match), `[15]=0`.
   - `CSR 6` (`PHY_CTRL_STAT`): Write `[0]=TX_EN, [1]=RX_EN, [2]=PHY_RST` (self-clearing), `[3]=TX_FLUSH` (self-clearing), `[4]=RX_FLUSH` (self-clearing), `[5]=CLR_ERR` (self-clearing, asserts `clr_late=1` and clears sticky `sync_hit, stuff_err, code_err, se0_det, rx_ovf`), `[6]=PIPE_TX_EN, [7]=PIPE_RX_EN`. Read `{rx_count[2:0], late_flag, rx_ovf, se0_det, code_err, stuff_err, sync_hit, rx_full, rx_empty, tx_empty, tx_full, tx_busy, rx_en, tx_en}`.
   - `CSR 7` (`MATCH_CFG`): `[15:8]=MATCH_MASK, [7:0]=MATCH_VAL`.
   - `CSR 8..11`: `CRC_POLY_LO`, `CRC_POLY_HI`, `CRC_LO`, `CRC_HI`.
   - `CSR 12` (`TX_DATA`): Write pushes `TX_FIFO`; Read returns `{13'd0, tx_count[2:0]}`.
   - `CSR 13` (`RX_DATA`): Read pops `RX_FIFO` (`0` if empty); Write pushes `RX_FIFO`.
4. Two 4-entry x 16-bit FIFOs: `TX_FIFO` push priority: core CSR 12 > `tx_ext_push` > host CSR 12 (accepted iff `tx_count < 4`); `RX_FIFO` pop priority: core CSR 13 > `rx_pipe_pop` > host CSR 13 (accepted iff `rx_count > 0`); PHY RX push accepted iff `rx_count < 4` else sets sticky `rx_ovf <= 1`. `tx_busy = tx_active || (tx_count != 0)`.
5. Pin ownership & idle: `phy_p0_drv = tx_en || (pin_drive == 2'd2 && force_se0)`. `phy_p1_drv = (pin_drive == 2'd2 && (tx_en || force_se0)) || (pin_drive == 2'd3 && tx_en)`. When `pin_drive == 2'd2 && force_se0`, drives `P0=0, P1=0, oe=1`. When `tx_en && !tx_active`, drives idle `P0 = idle_p0` (open-drain `oe = ~idle_p0, val = 0` for `pin_drive==1`; `oe = 1` otherwise), `P1 = ~idle_p0` (`pin_drive==2`), `P1 = cpol` (`pin_drive==3`).
6. Independent TX and RX fractional half-bit DPLLs (`EFF_PERIOD = (PERIOD==0)?12'd1:PERIOD`, `base_limit = EFF_PERIOD - 1`):
   - At wrap (`cnt == limit`): `{carry, frac_acc} <= frac_acc + FRAC; limit <= base_limit + carry; cnt <= 0`. `end_tick = (cnt == limit)`, `mid_tick = (cnt == (limit >> 1))`. Sub-phases: `0..2` for `LINE_MODE==5`, else `0..1`.
   - TX starts immediately from `TX_FIFO` when `tx_en && !tx_active && !tx_empty` (`tx_line_state <= idle_p0`), shifts seamless back-to-back words across `LINE_MODE 0..5` (`0` NRZ `e ^ (clocked?0:cpol)`, `1` NRZI-0 toggle on 0, `2` NRZI-1 toggle on 1, `3` Manchester `sym0=(~e)^cpol, sym1=e^cpol`, `4` Diff-Manchester `sym0=~st, sym1=(e==0)?st:sym0`, `5` PWM-3slot `sym0=1^cpol, sym1=e^cpol, sym2=0^cpol`), bit-stuffing (`STUFF_LEN != 0` inserts opposite bit without stepping CRC/shift), and `PIN_DRIVE==3` SPI modes 0..3 (when `DUPLEX==1`, RX samples `P2` on leading edge for `CPHA==0`, trailing edge for `CPHA==1`).
   - RX (`rx_in = diff_rx ? pin_in[0] : (rx_on_p0 ? pin_in[0] : pin_in[2])`): `SYNC_MODE 0` free-run; `1` edge-reset CDR (any edge on `rx_in` snaps `rx_phase<=0, rx_limit<=base_limit, rx_frac<=0, rx_cnt<=(base_limit>0?1:0)`, samples on `rx_phase==0` `end_tick`); `2` Manchester mid-bit CDR (first edge when `!dpll_locked` or any edge in `(rx_phase==0 && rx_cnt>(rx_limit>>1)) || (rx_phase==1 && rx_cnt<=(rx_limit>>1))` snaps `rx_phase<=1, rx_limit<=base_limit, rx_frac<=0, rx_cnt<=(base_limit>0?1:0)` and suppresses `mid_tick`; samples `h0`/`h1` on `mid_tick` of `phase 0/1`, sets `code_err` if `h0==h1`); `3` external clock on `P1` (`leading = cpol ? pin_fall[1] : pin_rise[1]`, `trailing = cpol ? pin_rise[1] : pin_fall[1]`, `CPHA==0` samples leading/shifts trailing, `CPHA==1` shifts leading/samples trailing).
7. RX framing: when `diff_rx && rx_en && !pin_in[0] && !pin_in[1]`, sets sticky `se0_det <= 1` and suppresses RX shifting while SE0 persists. When `match_en == 1`, shifts decoded bit `e` into 8-bit `match_win` (`{e, match_win[7:1]}` if `lsb_first` else `{match_win[6:0], e}`); on `(match_win_next & match_mask) == (match_val & match_mask)`, sets `sync_hit <= 1`, clears `match_en <= 0`, resets `rx_bit_cnt <= 0, rx_run_cnt <= 0` without pushing or stepping CRC. When `match_en == 0`, performs unstuffing (`stuff_err` on violation), steps CRC if `auto_crc_rx`, shifts `WORD_BITS+1` bits right-aligned into `RX_FIFO`.
