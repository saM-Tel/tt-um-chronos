Chronos-16 firmware (`fw/usb_ls.s`) implementing one low-speed USB host transaction on `tt_um_chronos` at 60 MHz: one SETUP token followed by one DATA0 payload. This is a scoped link demo, not a full USB enumeration stack.

## Loading and pins

- Assemble with `sw/assembler.assemble()`, load into lane 0 with `sw/loader.ChronosDriver.load_lane(0, words, start_pc=0)`, and call `start_lanes(0x1)`. The image is at most 512 words and uses only Chronos-16 instructions.
- Lane 0 PIN_MAP is `0x0010`: P0 is D+ on `uio[0]`, P1 is D- on `uio[1]`. Host initializes PKT[4]=0xAAAA, PKT[5]=0, PKT[16]=PKT[17]=0xAAAA and PKT[18]=0 as guard words so host MISO never reads uninitialized SRAM.

## Wire promises

1. Use 40 clock cycles per bit (1.5 Mbit/s), USB sync byte `0x80` LSB-first, zero-transition NRZI, low-speed idle J (D+=0, D-=1), differential drive, edge-sync CDR, and ones-only stuffing after six consecutive ones. Packets have no idle gaps between sync, PID, payload and CRC.
2. Transmit one SETUP token for address 0, endpoint 0: PID `0x2D`, eleven zero token bits, and CRC5 using reflected polynomial `0x14`, initial value and final XOR `0x1F`. After the token, drive SE0 for exactly 80 cycles and return to idle J for exactly 40 cycles.
3. Then receive one DATA0 packet containing payload bytes `0x12` and `0x34`: PID `0xC3`, CRC16 using reflected polynomial `0xA001`, initial value and final XOR `0xFFFF`. Check sync, stuffing and CRC before accepting the payload. On success write PKT[16]=0x0012 and PKT[17]=0x0034 and PKT[4]=0, then HALT and raise the lane IRQ.
4. Status is `0` for success, `1` for CRC error, `2` for receive timeout after 4096 cycles, and `3` for sync/stuffing error. On any error leave PKT[16] and PKT[17] at `0xAAAA`, write the status, and HALT. No output is unknown during the checked transactions.

## Verification

Run on `tt_um_chronos` at 60 MHz with `chip.usb_peer(dp='uio[0]', dm='uio[1]', speed='low')` or an equivalent pin-exact partner. The partner checks the SETUP PID, address, endpoint, CRC5, bit stuffing and EOP durations, then sends DATA0 with the payload and CRC16. Test both a good packet and a packet with one corrupted CRC bit; check PKT[4], PKT[16], PKT[17], IRQ/halt status and total simulation below 100000 cycles.
