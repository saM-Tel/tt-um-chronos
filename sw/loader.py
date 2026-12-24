"""Chronos Host SPI Mode 0 driver and transaction builder."""

from __future__ import annotations

REG_GLOBAL: int = 0
REG_CSR: int = 1
REG_PKT: int = 2
REG_IMEM_BASE: int = 4

GLOBAL_LANE_RUN: int = 0x0
GLOBAL_LANE_RESET: int = 0x1
GLOBAL_PIPE_CFG: int = 0x2
GLOBAL_IRQ_CTRL: int = 0x3
GLOBAL_LANE_PC_BASE: int = 0x4
GLOBAL_TIME_NOW: int = 0x8
GLOBAL_PIN_LIVE: int = 0x9
GLOBAL_CHIP_ID: int = 0xA
GLOBAL_TRIG_FORCE: int = 0xB


def _validate_range(name: str, value: int, lo: int, hi: int) -> None:
    if not (lo <= value <= hi):
        raise ValueError(f"{name} must be in {lo}..{hi}, got {value}")


def spi_cmd(is_write: bool, region: int, addr: int) -> int:
    """Encode a 16-bit Chronos SPI command word."""
    _validate_range("region", region, 0, 7)
    _validate_range("addr", addr, 0, 0xFFF)
    return ((1 if is_write else 0) << 15) | ((region & 7) << 12) | (addr & 0xFFF)


def encode_write(region: int, addr: int, words: list[int]) -> list[int]:
    """Build MOSI words for a Chronos SPI write transaction."""
    if not words:
        raise ValueError("words must not be empty")
    return [spi_cmd(True, region, addr), *(w & 0xFFFF for w in words)]


def encode_read(region: int, addr: int, count: int = 1) -> list[int]:
    """Build MOSI words for a Chronos SPI read transaction."""
    if count < 1:
        raise ValueError(f"count must be >= 1, got {count}")
    return [spi_cmd(False, region, addr), 0, *([0] * count)]


def decode_read(miso_words: list[int]) -> tuple[int, list[int]]:
    """Decode MISO words from a Chronos SPI read transaction."""
    if len(miso_words) < 2:
        raise ValueError(f"miso_words must have length >= 2, got {len(miso_words)}")
    if (miso_words[0] >> 8) != 0xC1:
        raise ValueError(
            f"invalid MISO header byte: expected 0xC1, got 0x{(miso_words[0] >> 8) & 0xFF:02X}"
        )
    return (miso_words[0] & 0xFF, list(miso_words[2:]))


def run_spi_on_step(
    step_fn,
    tx_words: list[int],
    half_period: int = 4,
    ui_hi: int = 0,
    uio_in: int = 0,
) -> list[int]:
    """Drive SPI Mode 0 pins through step_fn and return 16-bit MISO words."""
    if half_period < 4:
        raise ValueError(f"half_period must be >= 4, got {half_period}")
    if not tx_words:
        raise ValueError("tx_words must not be empty")

    hi = (ui_hi & 0x1F) << 3

    def _ui(cs_n: int, sck: int, mosi: int) -> int:
        return hi | ((mosi & 1) << 2) | ((sck & 1) << 1) | (cs_n & 1)

    total_bits = len(tx_words) * 16
    tx_bits = [((w >> b) & 1) for w in tx_words for b in range(15, -1, -1)]

    # Assert cs_n=0, sck=0, mosi=first bit for half_period cycles.
    ui_val = _ui(0, 0, tx_bits[0])
    for _ in range(half_period):
        step_fn(ui_val, uio_in)

    miso_words: list[int] = []
    cur_word = 0
    for i, bit in enumerate(tx_bits):
        next_bit = tx_bits[i + 1] if (i + 1) < total_bits else 0

        # Rising edge / sck=1: sample uo_out & 1 on the first cycle.
        ui_hi_sck = _ui(0, 1, bit)
        for c in range(half_period):
            uo_out, _, _ = step_fn(ui_hi_sck, uio_in)
            if c == 0:
                cur_word = ((cur_word << 1) | (uo_out & 1)) & 0xFFFF

        # Falling edge / sck=0: shift out next_bit.
        ui_lo_sck = _ui(0, 0, next_bit)
        for _ in range(half_period):
            step_fn(ui_lo_sck, uio_in)

        if (i & 15) == 15:
            miso_words.append(cur_word)
            cur_word = 0

    # Trailing hold with cs_n=0, sck=0.
    ui_hold = _ui(0, 0, 0)
    for _ in range(half_period):
        step_fn(ui_hold, uio_in)

    # Deassert cs_n=1, sck=0.
    ui_idle = _ui(1, 0, 0)
    for _ in range(half_period):
        step_fn(ui_idle, uio_in)

    return miso_words


class ChronosDriver:
    """High-level Chronos host driver over a word-level SPI transport."""

    def __init__(self, xfer_words):
        self._xfer_words = xfer_words

    def _write_status(self, region: int, addr: int, words: list[int]) -> int:
        miso = self._xfer_words(encode_write(region, addr, words))
        return miso[0] & 0xFF

    def _read_words(self, region: int, addr: int, count: int = 1) -> list[int]:
        miso = self._xfer_words(encode_read(region, addr, count))
        _, data = decode_read(miso)
        return data

    def read_chip_id(self) -> int:
        return self.read_global(GLOBAL_CHIP_ID)

    def read_global(self, addr: int) -> int:
        _validate_range("global addr", addr, 0, 0xFFF)
        return self._read_words(REG_GLOBAL, addr, 1)[0]

    def write_global(self, addr: int, value: int) -> int:
        _validate_range("global addr", addr, 0, 0xFFF)
        return self._write_status(REG_GLOBAL, addr, [value & 0xFFFF])

    def read_csr(self, lane: int, csr: int) -> int:
        _validate_range("lane", lane, 0, 3)
        _validate_range("csr", csr, 0, 15)
        return self._read_words(REG_CSR, (lane << 10) | csr, 1)[0]

    def write_csr(self, lane: int, csr: int, value: int) -> int:
        _validate_range("lane", lane, 0, 3)
        _validate_range("csr", csr, 0, 15)
        return self._write_status(REG_CSR, (lane << 10) | csr, [value & 0xFFFF])

    def write_pkt(self, addr: int, words: list[int]) -> int:
        _validate_range("pkt addr", addr, 0, 511)
        if not words:
            raise ValueError("words must not be empty")
        if addr + len(words) > 512:
            raise ValueError("pkt write exceeds SRAM size 512")
        return self._write_status(REG_PKT, addr, words)

    def read_pkt(self, addr: int, count: int) -> list[int]:
        _validate_range("pkt addr", addr, 0, 511)
        if count < 1:
            raise ValueError(f"count must be >= 1, got {count}")
        if addr + count > 512:
            raise ValueError("pkt read exceeds SRAM size 512")
        return self._read_words(REG_PKT, addr, count)

    def load_lane(self, lane: int, words: list[int], start_pc: int = 0) -> None:
        _validate_range("lane", lane, 0, 3)
        if not (1 <= len(words) <= 512):
            raise ValueError(f"len(words) must be in 1..512, got {len(words)}")
        _validate_range("start_pc", start_pc, 0, 511)
        self.reset_lanes(1 << lane)
        self._write_status(REG_IMEM_BASE + lane, 0, words)
        self.write_global(GLOBAL_LANE_PC_BASE + lane, start_pc)

    def start_lanes(self, mask: int) -> int:
        cur = self.read_global(GLOBAL_LANE_RUN)
        return self.write_global(GLOBAL_LANE_RUN, (cur | (mask & 0xF)) & 0xF)

    def stop_lanes(self, mask: int) -> int:
        cur = self.read_global(GLOBAL_LANE_RUN)
        return self.write_global(GLOBAL_LANE_RUN, cur & ~(mask & 0xF))

    def reset_lanes(self, mask: int) -> int:
        return self.write_global(GLOBAL_LANE_RESET, mask & 0xF)

    def configure_pipe(self, pipe_dst: list[int], loopback_mask: int = 0) -> int:
        if len(pipe_dst) != 4:
            raise ValueError(f"pipe_dst must have length 4, got {len(pipe_dst)}")
        for i, dst in enumerate(pipe_dst):
            _validate_range(f"pipe_dst[{i}]", dst, 0, 3)
        val = (
            ((loopback_mask & 0xFF) << 8)
            | (pipe_dst[3] << 6)
            | (pipe_dst[2] << 4)
            | (pipe_dst[1] << 2)
            | pipe_dst[0]
        )
        return self.write_global(GLOBAL_PIPE_CFG, val)

    def configure_irq(self, mask: int, clear_sw_mask: int = 0) -> int:
        val = ((clear_sw_mask & 0xF) << 8) | (mask & 0xFF)
        return self.write_global(GLOBAL_IRQ_CTRL, val)
