# one-shot: how it stands

Written by chip whenever somebody syncs, last by sjmt1g24. Open this repository in Chip Conductor (File, Open from GitHub), and the work goes on from here.

## Goals

- [x] Select Dedicated-SRAM Quad Lane Chronos architecture and finalize cycle-exact docs/spec.md at 60 MHz
- [x] Prove all seven Chronos hardware sub-blocks (7 of 7 parts proved)
- [x] Prove top-level Tiny Tapeout module tt_um_chronos and verify full-chip area, floorplan, and 60 MHz timing in 8x4 tiles (1 of 1 parts proved)
- [ ] Build assembler, host loader, and verified firmware programs (UART, SPI 0-3, I2C 100/400k, LS-USB, 10BASE-T Ethernet, and live multi-protocol bridge/sniffer)
- [ ] Prove cycle-exact equivalence against independent Python model, complete clean LibreLane 8x4 layout/sign-off, and generate submission repository

## Blocks

| Block | How it stands | Notes |
| --- | --- | --- |
| assembler | proved | Its tests pass and notice 78% of the planted faults. |
| crc_engine | proved | Its tests pass in Icarus and notice 96% of the planted faults. 3 of the faults stay in chip.toml as planted bugs, and Icarus notices them too. |
| fw_i2c | waits for a person | The designer handed in the same file twice, and it still fails. FAIL Icarus cannot read the design: -I: No such file or directory; Preprocessor failed with 1 er |
| fw_spi | in work |  |
| fw_uart | in work |  |
| host_if | proved | Its tests pass in Icarus and notice 90% of the planted faults. 3 of the faults stay in chip.toml as planted bugs, and Icarus notices them too. |
| lane | proved | Its tests pass in Icarus and notice 100% of the planted faults. A locked test was corrected 2 times. The reason: Agree. Per contracts/lane_core.md Promise 6 (`o |
| lane_core | proved | Its tests pass in Icarus and notice 99% of the planted faults. 3 of the faults stay in chip.toml as planted bugs, and Icarus notices them too. A locked test was |
| lane_phy | proved | Its tests pass in Icarus and notice 92% of the planted faults. |
| loader | proved | Its tests pass and notice 82% of the planted faults. |
| model | proved | Its tests pass and notice 84% of the planted faults. |
| pin_matrix | proved | Its tests pass in Icarus and notice 100% of the planted faults. 3 of the faults stay in chip.toml as planted bugs, and Icarus notices them too. |
| stream_router | proved | Its tests pass in Icarus and notice 98% of the planted faults. 3 of the faults stay in chip.toml as planted bugs, and Icarus notices them too. A locked test was |
| tt_um_chronos | proved | Its tests pass in Icarus and notice 100% of the planted faults. |

## The way

The way to the finished chip. The wish: Design a chip for this competition and take it all the way, from the first idea to the repository that is handed in: https://blog.janestreet.com/protocol-emulator-asic-competition/ Read that page first with `read_page`. If it says something else than this text, the page is right. What they want is a small programmable chip that speaks digital protocols in firmware: it reads pins, writes pins, counts cycles and hits exact times. After it is made, somebody has to be able to teach it a protocol that nobody thought of when it was designed. The PIO of the RP2040 and the PRU of TI are the known exam
- market: done. 11 finds in docs/market.md
- idea: done. Deadline Stream Fabric
- architecture: done. Dedicated-SRAM Quad Lane
- specification: done. 2 questions left to the conductor
- blocks: done. 8 of 8 proved
- software: open, and next
- model: open
- layout: open
- finished: open. Waits for the layout
- surprises: open. Waits for everything before it
- versions: open
- submission: open. Waits for everything else

What comes next (software):
Does the chip need software: an assembler, a boot program, firmware, a program on the computer next to it? Build each as a block of its own (`propose` with `makes`, such as sw/assembler.py), and list them with `software`. A chip that can be programmed is worth what its programs can do: besides the assembler and the loader, give it several programs in fw/ that show what it is for and what others of its kind cannot do, each with the top block in `uses`, so that it is tested on the finished design with real protocol partners at the pins. If it needs none, say why with the same tool.
