Programmable 32-bit Galois CRC and LFSR engine supporting MSB-first widths 1..32 and LSB-first reflected polynomials with single-cycle bit stepping and 16-bit CSR read/write access.

```verilog
module crc_engine (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        soft_rst,
    input  wire        crc_dir,
    input  wire [4:0]  crc_width,
    input  wire        step_en,
    input  wire        step_bit,
    input  wire        wr_poly_lo,
    input  wire        wr_poly_hi,
    input  wire        wr_state_lo,
    input  wire        wr_state_hi,
    input  wire [15:0] wdata,
    output reg  [31:0] poly,
    output reg  [31:0] state
);
```

| Port | Dir | Width | Meaning |
|---|---|---|---|
| `clk` | in | 1 | System clock (rising edge) |
| `rst_n` | in | 1 | Synchronous active-low reset |
| `soft_rst` | in | 1 | Synchronous active-high lane reset |
| `crc_dir` | in | 1 | `0`: MSB-first; `1`: LSB-first reflected |
| `crc_width` | in | 5 | Width minus one (`0..31` = 1..32 bits) for MSB-first mode |
| `step_en` | in | 1 | Advance CRC/LFSR by 1 bit on rising edge |
| `step_bit` | in | 1 | Input data bit when `step_en == 1` |
| `wr_poly_lo` | in | 1 | Write `wdata` to `poly[15:0]` |
| `wr_poly_hi` | in | 1 | Write `wdata` to `poly[31:16]` |
| `wr_state_lo` | in | 1 | Write `wdata` to `state[15:0]` |
| `wr_state_hi` | in | 1 | Write `wdata` to `state[31:16]` |
| `wdata` | in | 16 | Write data for polynomial or state half-words |
| `poly` | out | 32 | Current 32-bit polynomial register |
| `state` | out | 32 | Current 32-bit CRC/LFSR state register |

## Promises

1. On a rising edge of `clk` with `rst_n == 0` or `soft_rst == 1`, `poly <= 32'd0` and `state <= 32'd0` (taking priority over writes and `step_en`).
2. When `wr_poly_lo == 1`, `poly[15:0] <= wdata`; when `wr_poly_hi == 1`, `poly[31:16] <= wdata`. Both may be asserted independently or together.
3. When `step_en == 1` and neither `wr_state_lo` nor `wr_state_hi` is asserted, `state` updates in one clock cycle using the current `poly` and `state` values:
   - If `crc_dir == 1` (LSB-first reflected): `fb = state[0] ^ step_bit`; `state <= {1'b0, state[31:1]} ^ (fb ? poly : 32'd0)`.
   - If `crc_dir == 0` (MSB-first): `fb = state[crc_width] ^ step_bit`; `mask = 32'hFFFF_FFFF >> (5'd31 - crc_width)`; `state <= ({state[30:0], 1'b0} ^ (fb ? poly : 32'd0)) & mask`.
4. Explicit state writes (`wr_state_lo`, `wr_state_hi`) take priority over `step_en` on the half-word(s) being written: if `wr_state_lo == 1`, `state[15:0] <= wdata` (and if `step_en == 1` simultaneously and `wr_state_hi == 0`, `state[31:16]` holds its prior value — i.e., any `wr_state_lo || wr_state_hi` suppresses stepping for that cycle).
5. When `step_en == 0` and no write enable is asserted, `poly` and `state` hold their values unchanged.
6. Standard protocol check values must hold exactly:
   - IEEE 802.3 CRC-32 (`crc_dir=1, poly=32'hEDB88320, init=32'hFFFFFFFF`): feeding `"123456789"` LSB-first per byte yields `~state == 32'hCBF43926`, and feeding the 4 inverted FCS bytes (`~state`, LSB-first) yields residue `state == 32'hDEBB20E3`.
   - USB CRC-5 (`crc_dir=1, poly=32'h00000014, init=32'h0000001F`): feeding 11 data bits + 5 inverted CRC bits (`~state[4:0]`, LSB-first) yields reflected residue `state == 32'h00000006` (the 5-bit bit-reversal of the MSB-first USB 2.0 residue `5'b01100` = `0x0C`).
   - USB CRC-16 (`crc_dir=1, poly=32'h0000A001, init=32'h0000FFFF`): feeding data + 16 inverted CRC bits (`~state[15:0]`, LSB-first) yields residue `state == 32'h0000B001`.
   - CAN CRC-15 (`crc_dir=0, crc_width=5'd14, poly=32'h00004599, init=32'h00000000`): all bits above bit 14 remain `0` on every step, and `crc_width == 0` (1-bit CRC) and `crc_width == 31` (32-bit MSB-first CRC) mask cleanly without shift overflow.
