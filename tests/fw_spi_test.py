import os
import random
import sys

# Ensure sw/ is importable if needed
if "sw" not in sys.path and os.path.isdir("sw"):
    sys.path.insert(0, "sw")

import assembler
import loader
from chip_board import Chip


def _load_fw():
    with open("fw/spi.s", "r", encoding="utf-8") as f:
        src = f.read()
    return assembler.assemble(src)


def test_p1_assemble():
    try:
        words = _load_fw()
        if not isinstance(words, list) or len(words) == 0:
            print(f"FAIL p1_assemble: empty program ({words!r})")
            return
        if len(words) > 128:
            print(f"FAIL p1_assemble: program too large ({len(words)} > 128)")
            return
        print(f"PASS p1_assemble ({len(words)} words)")
    except Exception as e:
        print(f"FAIL p1_assemble: {e!r}")


def _make_driver(chip, ui_hi=0, uio_in=0):
    def step_fn(ui_in, uio_in_val=uio_in):
        chip.set(ui_in=ui_in)
        chip.step(1)
        uo = chip.bit("uo_out[0]") if (ui_in & 0x3) == 0x2 else 0
        return (uo, 0, 0)

    def xfer_words(tx_words):
        return loader.run_spi_on_step(step_fn, tx_words, half_period=4, ui_hi=ui_hi, uio_in=uio_in)

    return loader.ChronosDriver(xfer_words)


def _run_spi_mode(mode, tx_bytes, rx_bytes, dpll_cfg=0x0060):
    words = _load_fw()
    chip = Chip()
    drv = _make_driver(chip)

    # Reset and halt lane 0 before loading
    drv.write_global(loader.GLOBAL_LANE_RUN, 0x0)

    # Write parameters to Packet SRAM
    nbytes = len(tx_bytes)
    drv.write_pkt(0, [mode, dpll_cfg, nbytes])
    drv.write_pkt(16, tx_bytes)
    # Clear RX area
    drv.write_pkt(32, [0] * nbytes)

    # Load firmware into Lane 0 IMEM
    drv.load_lane(0, words, start_pc=0)

    # Attach external SPI target
    cpol = (mode >> 1) & 1
    tgt = chip.spi_target(
        sck="uio[1]",
        cs="uio[3]",
        mosi="uio[0]",
        miso="uio[2]",
        mode=mode,
        kind="fixed",
        replies=bytes(rx_bytes),
    )

    # Start Lane 0
    if hasattr(drv, "start_lanes"):
        drv.start_lanes(0x1)
    else:
        drv.write_global(loader.GLOBAL_LANE_RUN, 0x1)

    # Wait for lane 0 to halt (LANE_RUN bit 0 clears on HALT)
    halted = False
    for _ in range(200):
        chip.step(200)
        run_mask = drv.read_global(loader.GLOBAL_LANE_RUN)
        if (run_mask & 0x1) == 0:
            halted = True
            break

    if not halted:
        raise RuntimeError(f"mode {mode}: lane 0 did not halt in time")

    # Read back captured MISO bytes
    got_rx = drv.read_pkt(32, nbytes)

    # Check MOSI bytes received by external target
    got_mosi = []
    for item in tgt.items:
        if isinstance(item, (bytes, bytearray)):
            got_mosi.extend(list(item))
        elif isinstance(item, int):
            got_mosi.append(item)
        elif isinstance(item, dict):
            val = item.get("mosi", item.get("value"))
            if isinstance(val, (bytes, bytearray, list)):
                got_mosi.extend(list(val))
            elif isinstance(val, int):
                got_mosi.append(val)
        elif hasattr(item, "mosi"):
            val = item.mosi
            if isinstance(val, (bytes, bytearray)):
                got_mosi.extend(list(val))
            elif isinstance(val, int):
                got_mosi.append(val)

    return got_mosi, got_rx, cpol


def test_p2_config():
    try:
        # Basic check that firmware configures lane 0 and completes a 1-byte mode 0 transfer
        tx = [0xA5]
        rx = [0x3C]
        got_mosi, got_rx, _ = _run_spi_mode(0, tx, rx)
        if got_rx != rx:
            print(f"FAIL p2_config: expected rx={rx}, got {got_rx}")
            return
        print("PASS p2_config")
    except Exception as e:
        print(f"FAIL p2_config: {e!r}")


def test_p3_handshake_and_halt():
    try:
        # Multi-byte transfer including edge bytes
        tx = [0x00, 0xFF, 0xA5, 0x3C]
        rx = [0xFF, 0x00, 0x5A, 0xC3]
        got_mosi, got_rx, _ = _run_spi_mode(0, tx, rx)
        if got_rx != rx:
            print(f"FAIL p3_handshake_and_halt: expected rx={rx}, got {got_rx}")
            return
        print("PASS p3_handshake_and_halt")
    except Exception as e:
        print(f"FAIL p3_handshake_and_halt: {e!r}")


def test_p4_all_modes():
    try:
        rng = random.Random(42)
        edge_tx = [0x00, 0xFF, 0xA5, 0x3C]
        edge_rx = [0x00, 0xFF, 0xA5, 0x3C]
        for mode in (0, 1, 2, 3):
            tx = list(edge_tx) + [rng.randrange(256) for _ in range(4)]
            rx = list(edge_rx) + [rng.randrange(256) for _ in range(4)]
            got_mosi, got_rx, _ = _run_spi_mode(mode, tx, rx)
            if got_rx != rx:
                print(f"FAIL p4_all_modes: mode={mode} expected rx={rx}, got {got_rx}")
                return
            if got_mosi and got_mosi[: len(tx)] != tx:
                print(f"FAIL p4_all_modes: mode={mode} expected mosi={tx}, got {got_mosi}")
                return
        print("PASS p4_all_modes")
    except Exception as e:
        print(f"FAIL p4_all_modes: {e!r}")


if __name__ == "__main__":
    test_p1_assemble()
    test_p2_config()
    test_p3_handshake_and_halt()
    test_p4_all_modes()
