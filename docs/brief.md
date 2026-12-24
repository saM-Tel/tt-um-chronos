# An entry for Jane Street's Protocol Emulator ASIC Competition

Design a chip for this competition and take it all the way, from the first idea to the repository that is handed in: https://blog.janestreet.com/protocol-emulator-asic-competition/

Read that page first with `read_page`. If it says something else than this text, the page is right.

What they want is a small programmable chip that speaks digital protocols in firmware: it reads pins, writes pins, counts cycles and hits exact times. After it is made, somebody has to be able to teach it a protocol that nobody thought of when it was designed. The PIO of the RP2040 and the PRU of TI are the known examples. Do not copy either of them, nor another entry: make a design of your own, and know why it is better at this job.

## What it is judged by

There are no fixed weights. In this order, going by the page:

1. Flexibility: can new firmware make it speak protocols that it was not made for?
2. The write-up: can a stranger read it, and does it make clear what is new?
3. Which protocols are shown to work, and what this architecture can do that others cannot.
4. How well the design is thought through, and how well it is verified.

About four entries are going to be made in silicon, so a sound but ordinary design does not win. Few protocols on a strong architecture beat many on a weak one.

## Protocols

- UART, SPI in modes 0 to 3, and I2C at 100 and 400 kHz have to work, as programs on the finished design and with chip's own devices on the other side.
- Stretch goals: low-speed USB, and 10 Mbit Ethernet (Manchester). What the chip does itself there, such as line coding, checksums and clock recovery, counts more than what a program has to do.
- Also welcome: JTAG, SWD, PS/2, CAN, 1-Wire, WS2812.
- Several protocols at the same time, and both roles (controller and target), are a plus.

## Fixed by the competition

- IHP CMOS5L through Tiny Tapeout, at most 8x4 tiles: 1724.16 by 710.64 micrometres in all. Use the space well, and leave room for clock tree and wiring; about 60% full is a good aim.
- The top module is a Tiny Tapeout design with a name of its own that begins with tt_um_: ui_in[7:0], uo_out[7:0], uio_in[7:0], uio_out[7:0], uio_oe[7:0], ena, clk, rst_n. Digital pins only.
- Registers do not start at 0. The reset has to bring it into a known state, and the program is loaded again after every power-up. How it gets in is part of the design, and the microcontroller on the demo board (RP2350) is the natural host.
- The clock comes from outside, and up to 60 MHz is confirmed. Going out and coming back through the pads takes about 10 ns.
- IHP's memories may be used, as many as fit. Five are in this project already (see `macros`).
- Everything has to be documented: architecture, every instruction, an assembler, example programs, and how it was verified.
- AI may be used, if the write-up says how.

## How to work

- Decide everything yourself. Nobody is there to answer.
- First look at what exists, then put ideas side by side that really differ, and choose the one with the best chance to win that can still be finished.
- Split it into blocks that somebody can build and test from a contract of one or two pages. Blocks of 100 to 400 lines work well, and blocks that do not depend on each other can be built at the same time by four designers.
- Work out early whether it fits, with `estimate`.
- Programs show what the chip is worth. Besides the assembler and the loader, make one program for each protocol that you claim, each tested on the finished design, and at least one that shows what only this chip can do.
- Do not claim anything that a check here has not shown. Nothing has been tried on a board or in silicon, and the write-up says so.
