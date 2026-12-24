Python Host SPI Mode 0 driver and transaction builder (`sw/loader.py`) for Chronos supporting global register access, lane CSR/FIFO access, Packet SRAM bursts, halted-lane IMEM loading, and cycle-accurate SPI pin driving for both RP2350 hosts and RTL/model simulation.

```python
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

def spi_cmd(is_write: bool, region: int, addr: int) -> int: ...
def encode_write(region: int, addr: int, words: list[int]) -> list[int]: ...
def encode_read(region: int, addr: int, count: int = 1) -> list[int]: ...
def decode_read(miso_words: list[int]) -> tuple[int, list[int]]: ...
def run_spi_on_step(step_fn, tx_words: list[int], half_period: int = 4, ui_hi: int = 0, uio_in: int = 0) -> list[int]: ...

class ChronosDriver:
    def __init__(self, xfer_words): ...
    def read_chip_id(self) -> int: ...
    def read_global(self, addr: int) -> int: ...
    def write_global(self, addr: int, value: int) -> int: ...
    def read_csr(self, lane: int, csr: int) -> int: ...
    def write_csr(self, lane: int, csr: int, value: int) -> int: ...
    def write_pkt(self, addr: int, words: list[int]) -> int: ...
    def read_pkt(self, addr: int, count: int) -> list[int]: ...
    def load_lane(self, lane: int, words: list[int], start_pc: int = 0) -> None: ...
    def start_lanes(self, mask: int) -> int: ...
    def stop_lanes(self, mask: int) -> int: ...
    def reset_lanes(self, mask: int) -> int: ...
    def configure_pipe(self, pipe_dst: list[int], loopback_mask: int = 0) -> int: ...
    def configure_irq(self, mask: int, clear_sw_mask: int = 0) -> int: ...
```

| Symbol | Meaning |
|---|---|
| `spi_cmd` | Encodes `((1 if is_write else 0) << 15) \| ((region & 7) << 12) \| (addr & 0xFFF)` |
| `encode_write` | Returns `[spi_cmd(True, region, addr), *(w & 0xFFFF for w in words)]` |
| `encode_read` | Returns `[spi_cmd(False, region, addr), 0, *([0] * count)]` (Word 0 CMD, Word 1 dummy, Words 2.. read slots) |
| `decode_read` | Validates `len(miso_words) >= 2` and `(miso_words[0] >> 8) == 0xC1` (raises `ValueError` otherwise); returns `(miso_words[0] & 0xFF, list(miso_words[2:]))` |
| `run_spi_on_step` | Drives SPI Mode 0 pins `(ui_in, uio_in)` through `step_fn(ui_in, uio_in) -> (uo_out, uio_out, uio_oe)` with `half_period >= 4` cycles per half-SCK, returning 16-bit MISO words |
| `ChronosDriver` | High-level host API using transport callable `xfer_words(tx_words: list[int]) -> list[int]` |

## Promises

1. `spi_cmd(is_write, region, addr)` validates `0 <= region <= 7` and `0 <= addr <= 0xFFF` (raising `ValueError` otherwise) and packs bit 15 = `is_write`, bits 14..12 = `region`, bits 11..0 = `addr`.
2. `encode_write` raises `ValueError` if `words` is empty; `encode_read` raises `ValueError` if `count < 1`. `decode_read` raises `ValueError` if `len(miso_words) < 2` or `(miso_words[0] >> 8) != 0xC1`.
3. `run_spi_on_step(step_fn, tx_words, half_period=4, ui_hi=0, uio_in=0)` raises `ValueError` if `half_period < 4` or `tx_words` is empty. It drives `ui_in = ((ui_hi & 0x1F) << 3) | (mosi << 2) | (sck << 1) | cs_n`:
   - Holds `cs_n=0, sck=0, mosi=(tx_words[0] >> 15) & 1` for `half_period` cycles so 2-FF synchronizer detects `cs_fall` and updates `uo_out[0]`.
   - For every word and bit `15..0` MSB-first: drives `sck=1, mosi=bit` for `half_period` cycles (sampling `uo_out & 1` on the first cycle of `sck=1`), then drives `sck=0, mosi=next_bit` for `half_period` cycles.
   - Finishes with `half_period` cycles of `cs_n=0, sck=0` followed by `half_period` cycles of `cs_n=1, sck=0`, returning exact `len(tx_words)` 16-bit MISO words.
4. `ChronosDriver` methods map 1-to-1 to Chronos Host SPI regions and global registers (`0x0..0xB`), validating lane index `0..3`, CSR `0..15`, SRAM addresses `0..511`, and returning `status_byte` (from `miso_words[0] & 0xFF`) on writes and exact 16-bit values on reads:
   - `write_csr`/`read_csr` uses `region = 1`, `addr = (lane << 10) | csr`.
   - `load_lane(lane, words, start_pc=0)` validates `0 <= lane <= 3`, `1 <= len(words) <= 512`, `0 <= start_pc <= 511`; resets the lane (`reset_lanes(1 << lane)`), burst-writes `words` to `region = 4 + lane` starting at `addr = 0`, and writes `start_pc` to `GLOBAL_LANE_PC_BASE + lane`.
   - `configure_pipe(pipe_dst, loopback_mask=0)` validates `len(pipe_dst) == 4` with entries `0..3` and writes `((loopback_mask & 0xFF) << 8) | (pipe_dst[3] << 6) | (pipe_dst[2] << 4) | (pipe_dst[1] << 2) | pipe_dst[0]` to `GLOBAL_PIPE_CFG`.
   - `configure_irq(mask, clear_sw_mask=0)` writes `((clear_sw_mask & 0xF) << 8) | (mask & 0xFF)` to `GLOBAL_IRQ_CTRL`.
5. Tested end-to-end against a cycle-accurate mock SPI responder matching `host_if` + 2-FF input synchronizer latency (verifying `CHIP_ID = 0xC405`, burst reads/writes, `load_lane`, `configure_pipe`, and error handling).
