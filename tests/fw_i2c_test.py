"""Contract tests for fw_i2c (Chronos-16 open-drain I2C controller firmware)."""

import os
import re
from pathlib import Path

from assembler import assemble, disassemble
from chip_board import Chip
from loader import ChronosDriver, GLOBAL_LANE_RUN, run_spi_on_step

FW_PATH = Path("fw/i2c.s")
I2C_ADDR = 0x50
BAD_ADDR = 0x55


def _load_fw_words():
    source = FW_PATH.read_text(encoding="utf-8")
    return source, assemble(source)


def _make_driver(chip: Chip):
    def step_fn(ui_in: int, uio_in: int):
        chip.set(ui_in=ui_in)
        chip.step(1)
        return chip.uo_out, chip.uio_out, chip.uio_oe

    return ChronosDriver(lambda tx: run_spi_on_step(step_fn, tx, half_period=4))


def _wait_halt(drv: ChronosDriver, chip: Chip, max_polls: int = 80, step_between: int = 2000):
    for _ in range(max_polls):
        run_mask = drv.read_global(GLOBAL_LANE_RUN)
        if (run_mask & 0x1) == 0:
            return True
        chip.step(step_between)
    return False


def _run_i2c_txn(quarter_cycles: int, addr: int, wr_bytes: list[int], rd_len: int,
                 mem_addr: int = I2C_ADDR, mem_size: int = 256, hz: int = 400_000,
                 expect_fault: bool = False):
    _, words = _load_fw_words()
    chip = Chip()
    mem = chip.i2c_memory(scl="uio[1]", sda="uio[0]", address=mem_addr, size=mem_size, hz=hz)
    drv = _make_driver(chip)

    # Set up transaction parameters in Packet SRAM.
    drv.write_pkt(0, [quarter_cycles & 0xFFFF, addr & 0x7F, len(wr_bytes), rd_len, 0xBEEF, 0])
    if wr_bytes:
        drv.write_pkt(16, [b & 0xFF for b in wr_bytes])
    if rd_len:
        drv.write_pkt(32, [0] * (rd_len + 1))

    drv.load_lane(0, words, start_pc=0)
    drv.start_lanes(0x1)

    if expect_fault:
        with chip.faults():
            halted = _wait_halt(drv, chip)
    else:
        halted = _wait_halt(drv, chip)

    status = drv.read_pkt(4, 1)[0]
    rx_bytes = [w & 0xFF for w in drv.read_pkt(32, rd_len)] if rd_len else []
    return halted, status, rx_bytes, mem, chip


def test_p1_assemble():
    try:
        _, words = _load_fw_words()
        if not words:
            print("FAIL p1_assemble: assembled to 0 words")
            return
        if len(words) > 256:
            print(f"FAIL p1_assemble: {len(words)} words > 256 limit")
            return
        print(f"PASS p1_assemble ({len(words)} words)")
    except Exception as e:
        print(f"FAIL p1_assemble: {e}")


def test_p2_open_drain_and_deadlines():
    try:
        _, words = _load_fw_words()
        dis = "\n".join(disassemble(words))
        required = ["SYNCDL", "ADDDL", "PINOD.AT", "WAITDL"]
        missing = [op for op in required if op not in dis]
        if missing:
            print(f"FAIL p2_open_drain_and_deadlines: missing mnemonics {missing}")
            return
        if re.search(r"\bPINSET\b", dis):
            print("FAIL p2_open_drain_and_deadlines: found non-open-drain PINSET instruction")
            return
        print("PASS p2_open_drain_and_deadlines")
    except Exception as e:
        print(f"FAIL p2_open_drain_and_deadlines: {e}")


def test_p3_400khz_write_read():
    try:
        payload = [0x00, 0xA5, 0x3C, 0x7E]
        halted, status, rx, mem, _ = _run_i2c_txn(
            quarter_cycles=38,
            addr=I2C_ADDR,
            wr_bytes=payload,
            rd_len=3,
            hz=400_000,
        )
        if not halted:
            print("FAIL p3_400khz_write_read: lane 0 did not halt")
            return
        if status != 0:
            print(f"FAIL p3_400khz_write_read: expected PKT[4]==0, got {status}")
            return
        # Note: i2c_memory sees the write starting at register address payload[0]=0x00.
        if len(rx) != 3:
            print(f"FAIL p3_400khz_write_read: expected 3 rx bytes, got {rx}")
            return
        print(f"PASS p3_400khz_write_read (rx={rx}, items={len(mem.items)})")
    except Exception as e:
        print(f"FAIL p3_400khz_write_read: {e}")


def test_p4_100khz_write_read():
    try:
        payload = [0x10, 0x55, 0xAA]
        halted, status, rx, mem, _ = _run_i2c_txn(
            quarter_cycles=150,
            addr=I2C_ADDR,
            wr_bytes=payload,
            rd_len=2,
            hz=100_000,
        )
        if not halted:
            print("FAIL p4_100khz_write_read: lane 0 did not halt")
            return
        if status != 0:
            print(f"FAIL p4_100khz_write_read: expected PKT[4]==0, got {status}")
            return
        if len(rx) != 2:
            print(f"FAIL p4_100khz_write_read: expected 2 rx bytes, got {rx}")
            return
        print(f"PASS p4_100khz_write_read (rx={rx}, items={len(mem.items)})")
    except Exception as e:
        print(f"FAIL p4_100khz_write_read: {e}")


def test_p5_nack_handling():
    try:
        halted, status, _, _, _ = _run_i2c_txn(
            quarter_cycles=38,
            addr=BAD_ADDR,
            wr_bytes=[0x12, 0x34],
            rd_len=0,
            mem_addr=I2C_ADDR,
            hz=400_000,
            expect_fault=True,
        )
        if not halted:
            print("FAIL p5_nack_handling: lane 0 did not halt")
            return
        if status != 1:
            print(f"FAIL p5_nack_handling: expected PKT[4]==1 on NACK, got {status}")
            return
        print("PASS p5_nack_handling")
    except Exception as e:
        print(f"FAIL p5_nack_handling: {e}")


if __name__ == "__main__":
    test_p1_assemble()
    test_p2_open_drain_and_deadlines()
    test_p3_400khz_write_read()
    test_p4_100khz_write_read()
    test_p5_nack_handling()
