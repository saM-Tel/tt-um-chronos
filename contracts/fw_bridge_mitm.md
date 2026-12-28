Chronos-16 firmware (`fw/bridge_mitm.s`) implementing a four-lane concurrent UART bridge and two timestamped pin sniffers on `tt_um_chronos` at 60 MHz, without RTL changes.

## Loading, pins and packet SRAM

- The source has four entries: `lane0` at `.org 0`, `lane1` at `.org 128`, `lane2` at `.org 256`, and `lane3` at `.org 384`; the complete image is at most 512 words. The host loads the complete image into every lane and starts lanes 0..3 at PC 0, 128, 256 and 384 respectively, with `start_lanes(0xF)`.
- Host writes `PKT[0]=N` UART bytes (1..8), `PKT[1]=S` sniff events per sniffer (1..4), and `PKT[2]=DPLL_CFG` (`0x1047` for 115200 baud or `0x01E0` for 1 Mbaud). It also writes trailing guard words at `PKT[16+N]`, `PKT[32+2*S]` and `PKT[64+2*S]` so host MISO reads never expose uninitialized SRAM.
- PIN_MAP is `0x0000` for lane 0 (`P0=uio[0]` RX), `0x0001` for lane 1 (`P0=uio[1]` TX), `0x0002` for lane 2 (`P0=uio[2]` sniff), and `0x0003` for lane 3 (`P0=uio[3]` sniff). Lane 1 idles high with `PIN_OUT=0x0011`.
- `PKT[16+i]` receives lane 0 byte `i` in bits `[7:0]`. Lane 2 writes event `i` as timestamp at `PKT[32+2*i]` and masked P0 level at `PKT[33+2*i]`; lane 3 uses `PKT[64+2*i]` and `PKT[65+2*i]`.

## Promises

1. `fw/bridge_mitm.s` assembles with `sw/assembler.assemble()` with zero errors, fits the four entry ranges, and uses only the Chronos-16 ISA.
2. Lane 0 configures `DPLL_CFG=PKT[2]`, `PHY_CFG=0x40A0` (NRZ, edge-reset CDR, LSB-first, RX on P0), and `STUFF_CFG=0x0090` (10-bit frames). For each of N bytes it receives an 8N1 frame from `uio[0]`, writes the data byte to `PKT[16+i]`, and sends the 10-bit `{stop,data[7:0],start}` frame to lane 1's TX_FIFO with blocking `SEND`. After the last send it issues `TRIG 1`, disables RX, and executes `HALT`.
3. Lane 1 configures the same DPLL and `PHY_CFG=0x0080`, `STUFF_CFG=0x0090`, enables TX, and transmits each forwarded frame on `uio_out[1]` with idle high. After the lane-0 trigger it waits for `TX_BUSY=0`, disables TX, leaves `uio_out[1]=1` and `uio_oe[1]=1`, and executes `HALT`. An external UART receiver decodes exactly the N original bytes at both 115200 baud and 1 Mbaud.
4. Lanes 2 and 3 each wait for S rising edges on their P0 input. On each wake they store `STAMP <= TIME` and the masked P0 level in their assigned packet locations, in event order, then execute `HALT`. The timestamps are the hardware wake timestamps, not host timestamps.
5. All four lanes run concurrently and halt after their assigned work. The host can read back N, S, received bytes, both timestamp logs, `halted_inst`, and IRQ status; no output is unknown during the checked transactions.
6. Verified on `tt_um_chronos` at 60 MHz with external UART partners and GPIO partners, including `0x00`, `0xFF`, `0x55`, and `0xA5`, with all four lanes active and total simulation below 200,000 cycles.
