Two-stage input synchronizers, 8-bit wired-AND internal loopback, 4-lane 4-pin input muxing and wired-AND output resolution for Tiny Tapeout pins, plus the 16-bit global cycle counter TIME.

```verilog
module pin_matrix (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [7:0]  ui_in,
    input  wire [7:0]  uio_in,
    output wire [5:0]  uo_out_hi,
    output wire [7:0]  uio_out,
    output wire [7:0]  uio_oe,
    output wire        host_cs_n_s,
    output wire        host_sck_s,
    output wire        host_mosi_s,
    input  wire [7:0]  loopback_en,
    input  wire        time_wr_en,
    input  wire [15:0] time_wr_data,
    output reg  [15:0] time_now,
    output wire [15:0] pin_live,
    input  wire [63:0] lane_pin_map,
    input  wire [15:0] lane_pin_out,
    input  wire [15:0] lane_pin_oe,
    output wire [15:0] lane_pin_in
);
```

| Port | Dir | Width | Meaning |
|---|---|---|---|
| `clk`, `rst_n` | in | 1 | System clock and synchronous active-low reset |
| `ui_in`, `uio_in` | in | 8 | Raw Tiny Tapeout external input pins |
| `uo_out_hi` | out | 6 | Resolved dedicated protocol outputs `uo_out[7:2]` (logical pins `8..13`) |
| `uio_out`, `uio_oe` | out | 8 | Resolved bidirectional pin outputs and output-enables (`uio[7:0]`, logical pins `0..7`) |
| `host_cs_n_s`, `host_sck_s`, `host_mosi_s` | out | 1 | 2-FF synchronized `ui_in[0]`, `ui_in[1]`, `ui_in[2]` |
| `loopback_en` | in | 8 | Per-bit internal wired-AND loopback enable for `uio[7:0]` |
| `time_wr_en`, `time_wr_data` | in | 1/16 | Synchronous load enable and value for global cycle counter `time_now` |
| `time_now` | out | 16 | Global 16-bit free-running cycle counter |
| `pin_live` | out | 16 | Resolved 16-bit logical input bus `PIN_IN[15:0]` |
| `lane_pin_map` | in | 64 | 4 lanes x 16-bit `PIN_MAP` (`lane L` = `[L*16 +: 16]`, `{P3,P2,P1,P0}` each 4 bits) |
| `lane_pin_out`, `lane_pin_oe` | in | 16 | 4 lanes x 4-bit `{P3..P0}` output values and output-enables (`lane L` = `[L*4 +: 4]`) |
| `lane_pin_in` | out | 16 | 4 lanes x 4-bit `{P3..P0}` muxed input levels (`lane L` = `[L*4 +: 4]`) |

## Promises

1. All 16 external inputs (`ui_in[7:0]` and `uio_in[7:0]`) pass through 2-stage rising-edge flip-flop synchronizers (`s1 <= raw; s2 <= s1;`). On `!rst_n`, `ui_in[0]`'s synchronizer stages reset to `1` (`host_cs_n_s == 1`); all other synchronizer stages reset to `0`. Thus any external change on `ui_in` or `uio_in` appears on `host_*_s` or `pin_live` exactly 2 rising clock edges later.
2. Output resolution is purely combinational across all 16 lane pin slots `(L = 0..3, j = 0..3)`, where slot `(L, j)` targets physical pin index `idx = lane_pin_map[L*16 + j*4 +: 4]` with `(oe, val) = (lane_pin_oe[L*4 + j], lane_pin_out[L*4 + j])`:
   - For `k` in `0..7`: `uio_oe[k]` is `1` iff at least one slot targets `k` with `oe == 1`. `uio_out[k]` is `0` if any slot targets `k` with `oe == 1 && val == 0` (wired-AND dominant low), else `1` if any slot targets `k` with `oe == 1 && val == 1`, else `0`.
   - For `k` in `8..13`: `uo_out_hi[k - 8]` is `0` if any slot targets `k` with `oe == 1 && val == 0`, else `1` if any slot targets `k` with `oe == 1 && val == 1`, else `0`.
   - Indices `14` and `15` drive no external pin.
3. Internal loopback register `loopback_val[7:0]` resets to `8'hFF` on `!rst_n` and updates every clock edge to `loopback_val[k] <= ~(uio_oe[k] & ~uio_out[k])` (so `0` iff any lane drives pin `k` low with `oe == 1`, else `1` simulating a pull-up).
4. Dedicated output readback register `uo_rb[2:0]` resets to `3'b000` on `!rst_n` and updates every clock edge to `uo_rb <= uo_out_hi[2:0]` (readback of `uo_out[4:2]`).
5. `pin_live[15:0]` is formed combinationally as:
   - `pin_live[k] = loopback_en[k] ? loopback_val[k] : uio_in_s2[k]` for `k` in `0..7`.
   - `pin_live[12:8] = ui_in_s2[7:3]`.
   - `pin_live[15:13] = uo_rb[2:0]`.
6. For each lane `L` in `0..3` and pin `j` in `0..3`, `lane_pin_in[L*4 + j] = pin_live[lane_pin_map[L*16 + j*4 +: 4]]`.
7. `time_now` resets to `16'h0000` on `!rst_n`. On every rising clock edge with `rst_n == 1`, if `time_wr_en == 1`, `time_now <= time_wr_data`; otherwise `time_now <= time_now + 16'd1` (wrapping `16'hFFFF` to `16'h0000`).
