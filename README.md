# Chronos

A programmable protocol emulator for the Jane Street protocol-emulator ASIC competition, as a Tiny Tapeout entry on IHP-SG13 (8x4 tile, 60 MHz target, confirmed by Tiny Tapeout).

Instead of hard-wiring protocols, Chronos runs small programs on four dedicated lanes. Each lane has its own 512x16 instruction SRAM and its own fractional-N PHY, and all four share a packet SRAM with zero-copy inter-lane pipes. A protocol is firmware: an assembler, a host loader, and a `.s` program. No RTL change is needed to teach it a new protocol.

## What it does

- Four concurrent lanes, each a 16-bit RISC core with pin, deadline and PHY instructions.
- Per-lane fractional-N PHY: NRZ, NRZI-0/1, Manchester, PWM, stuffing, programmable CRC (1-32 bits), sync-word matcher, and a DPLL/CDR for external-clock and edge-reset modes.
- Shared packet SRAM (512x16) with zero-copy pipes between lanes, plus a stream router for host packet access.
- Host SPI interface: program load, CSR access, packet memory, and lane control, with a Python assembler and loader (`sw/assembler.py`, `sw/loader.py`).
- Firmware included: UART, SPI modes 0-3, I2C, LS-USB, 10BASE-T, CAN, SWD, JTAG, PS/2, WS2812, and a bridge/MITM sniffer.

## How it is verified

- All 8 RTL blocks are proved with Icarus testbenches that catch 90-100% of planted faults (lane, lane_core, pin_matrix, tt_um_chronos at 100%).
- An independent, cycle-exact Python model (`sw/model.py`, standard library only, written from `docs/spec.md`) is compared against the RTL on random inputs; it matches on 19 rounds of 6000 cycles.
- Firmware suites drive the chip through the host SPI interface and check protocol behaviour at the pins.

## Layout

Hardening runs on GitHub Actions (`.github/workflows/harden.yml`, LibreLane, IHP-SG13). The tuned netlist measured 512,203 µm², up to 62 MHz, at 47.53 pJ per cycle (gated clocks). Layout is in progress; the design is not yet signed off.

## Files

- `rtl/` — the chip: `tt_um_chronos`, `lane`, `lane_core`, `lane_phy`, `pin_matrix`, `host_if`, `crc_engine`, `stream_router`.
- `sw/` — assembler, host loader, and the independent model.
- `fw/` — protocol firmware programs.
- `contracts/` — per-block contracts (promises the tests check).
- `docs/spec.md` — the specification the model was written from.
- `tests/` — RTL testbenches and firmware/model test suites.

## Use

Assemble a firmware program with `sw/assembler.py`, load it into a lane's IMEM and start it with `sw/loader.py` (see `contracts/loader.md` and `contracts/fw_uart.md` for the host sequence). The top block is `tt_um_chronos` with the standard Tiny Tapeout pins: `ui_in`, `uo_out`, `uio_in`, `uio_out`, `uio_oe`, `ena`, `clk`, `rst_n`.

Deadline: 2027-01-18 (11:59pm AoE).
