import random
import sys

import loader


def check_raises_value_error(fn, desc):
    try:
        fn()
    except ValueError:
        return
    except Exception as e:
        raise AssertionError(f"{desc}: expected ValueError, got {type(e).__name__}: {e}")
    raise AssertionError(f"{desc}: expected ValueError, but no exception was raised")


def test_constants():
    assert loader.REG_GLOBAL == 0
    assert loader.REG_CSR == 1
    assert loader.REG_PKT == 2
    assert loader.REG_IMEM_BASE == 4

    assert loader.GLOBAL_LANE_RUN == 0x0
    assert loader.GLOBAL_LANE_RESET == 0x1
    assert loader.GLOBAL_PIPE_CFG == 0x2
    assert loader.GLOBAL_IRQ_CTRL == 0x3
    assert loader.GLOBAL_LANE_PC_BASE == 0x4
    assert loader.GLOBAL_TIME_NOW == 0x8
    assert loader.GLOBAL_PIN_LIVE == 0x9
    assert loader.GLOBAL_CHIP_ID == 0xA
    assert loader.GLOBAL_TRIG_FORCE == 0xB


def test_promise_1_spi_cmd():
    test_constants()

    # Exact edge values
    assert loader.spi_cmd(False, 0, 0) == 0x0000
    assert loader.spi_cmd(True, 0, 0) == 0x8000
    assert loader.spi_cmd(False, 7, 0xFFF) == 0x7FFF
    assert loader.spi_cmd(True, 7, 0xFFF) == 0xFFFF
    assert loader.spi_cmd(True, 4, 0x123) == 0xC123
    assert loader.spi_cmd(False, 1, 0x40A) == 0x140A

    # Invalid region
    check_raises_value_error(lambda: loader.spi_cmd(False, -1, 0), "region=-1")
    check_raises_value_error(lambda: loader.spi_cmd(True, 8, 0), "region=8")
    check_raises_value_error(lambda: loader.spi_cmd(False, 100, 0), "region=100")

    # Invalid addr
    check_raises_value_error(lambda: loader.spi_cmd(False, 0, -1), "addr=-1")
    check_raises_value_error(lambda: loader.spi_cmd(True, 0, 0x1000), "addr=0x1000")
    check_raises_value_error(lambda: loader.spi_cmd(False, 7, 0xFFFF), "addr=0xFFFF")

    # Random sweep
    rng = random.Random(101)
    for _ in range(500):
        is_write = bool(rng.randint(0, 1))
        region = rng.randint(0, 7)
        addr = rng.randint(0, 0xFFF)
        expected = ((1 if is_write else 0) << 15) | (region << 12) | addr
        got = loader.spi_cmd(is_write, region, addr)
        assert got == expected, f"spi_cmd({is_write}, {region}, {addr:#x}) = {got:#x} != {expected:#x}"


def test_promise_2_encode_decode():
    # encode_write
    check_raises_value_error(lambda: loader.encode_write(0, 0, []), "encode_write empty")
    assert loader.encode_write(0, 0xA, [0x1234]) == [0x800A, 0x1234]
    assert loader.encode_write(2, 0x10, [0x1FFFF, -1, 0]) == [0xA010, 0xFFFF, 0xFFFF, 0x0000]
    check_raises_value_error(lambda: loader.encode_write(8, 0, [1]), "encode_write bad region")
    check_raises_value_error(lambda: loader.encode_write(0, 0x1000, [1]), "encode_write bad addr")

    # encode_read
    check_raises_value_error(lambda: loader.encode_read(0, 0, 0), "encode_read count=0")
    check_raises_value_error(lambda: loader.encode_read(0, 0, -5), "encode_read count=-5")
    assert loader.encode_read(0, 0xA) == [0x000A, 0, 0]
    assert loader.encode_read(2, 0x1F, 4) == [0x201F, 0, 0, 0, 0, 0]
    check_raises_value_error(lambda: loader.encode_read(-1, 0, 1), "encode_read bad region")
    check_raises_value_error(lambda: loader.encode_read(0, 0x1000, 1), "encode_read bad addr")

    # decode_read
    check_raises_value_error(lambda: loader.decode_read([]), "decode_read empty")
    check_raises_value_error(lambda: loader.decode_read([0xC100]), "decode_read len=1")
    check_raises_value_error(lambda: loader.decode_read([0xC000, 0]), "decode_read bad magic 0xC0")
    check_raises_value_error(lambda: loader.decode_read([0x0000, 0, 1]), "decode_read bad magic 0x00")
    check_raises_value_error(lambda: loader.decode_read([0xC200, 0, 1]), "decode_read bad magic 0xC2")

    status, data = loader.decode_read([0xC15A, 0xDEAD])
    assert status == 0x5A and data == [], f"got ({status:#x}, {data})"

    status, data = loader.decode_read([0xC1FF, 0x1234, 0xABCD, 0x0001])
    assert status == 0xFF and data == [0xABCD, 0x0001], f"got ({status:#x}, {data})"

    # Random round-trip shape check
    rng = random.Random(202)
    for _ in range(200):
        count = rng.randint(1, 32)
        region = rng.randint(0, 7)
        addr = rng.randint(0, 0xFFF)
        tx = loader.encode_read(region, addr, count)
        assert len(tx) == count + 2
        assert tx[0] == loader.spi_cmd(False, region, addr)
        assert tx[1:] == [0] * (count + 1)

        st = rng.randint(0, 0xFF)
        payload = [rng.randint(0, 0xFFFF) for _ in range(count)]
        rx = [0xC100 | st, 0xBEEF] + payload
        got_st, got_data = loader.decode_read(rx)
        assert got_st == st and got_data == payload


def _make_spi_slave(miso_words_out):
    """Simple cycle-level SPI Mode 0 slave that records MOSI words and pin trace."""
    trace = []
    rx_words = []
    state = {
        "prev_cs": 1,
        "prev_sck": 0,
        "word_idx": 0,
        "bit_idx": 15,
        "cur_rx": 0,
        "miso_bit": 0,
    }

    def step_fn(ui_in, uio_in):
        cs_n = ui_in & 1
        sck = (ui_in >> 1) & 1
        mosi = (ui_in >> 2) & 1
        trace.append((ui_in, uio_in))

        if state["prev_cs"] == 1 and cs_n == 0:
            state["word_idx"] = 0
            state["bit_idx"] = 15
            state["cur_rx"] = 0
            w = miso_words_out[0] if miso_words_out else 0
            state["miso_bit"] = (w >> 15) & 1
        elif cs_n == 0:
            if state["prev_sck"] == 0 and sck == 1:
                state["cur_rx"] = (state["cur_rx"] << 1) | mosi
                if state["bit_idx"] == 0:
                    rx_words.append(state["cur_rx"] & 0xFFFF)
                    state["cur_rx"] = 0
                    state["word_idx"] += 1
                    state["bit_idx"] = 15
                else:
                    state["bit_idx"] -= 1
            elif state["prev_sck"] == 1 and sck == 0:
                idx = state["word_idx"]
                w = miso_words_out[idx] if idx < len(miso_words_out) else 0
                state["miso_bit"] = (w >> state["bit_idx"]) & 1
        else:
            state["miso_bit"] = 0

        state["prev_cs"] = cs_n
        state["prev_sck"] = sck
        return (state["miso_bit"], 0, 0)

    return step_fn, trace, rx_words


def test_promise_3_run_spi_on_step():
    dummy_step = lambda ui, uio: (0, 0, 0)
    check_raises_value_error(lambda: loader.run_spi_on_step(dummy_step, [0x1234], half_period=3), "half_period=3")
    check_raises_value_error(lambda: loader.run_spi_on_step(dummy_step, [0x1234], half_period=0), "half_period=0")
    check_raises_value_error(lambda: loader.run_spi_on_step(dummy_step, [0x1234], half_period=-1), "half_period=-1")
    check_raises_value_error(lambda: loader.run_spi_on_step(dummy_step, []), "empty tx_words")

    # Exact timing and pin encoding check
    tx = [0xA55A, 0x0001]
    miso_expected = [0xC10F, 0x5AA5]
    hp = 4
    ui_hi = 0x15
    uio_in = 0xAA
    step_fn, trace, slave_rx = _make_spi_slave(miso_expected)
    got_miso = loader.run_spi_on_step(step_fn, tx, half_period=hp, ui_hi=ui_hi, uio_in=uio_in)

    assert got_miso == miso_expected, f"miso mismatch: {got_miso} != {miso_expected}"
    assert slave_rx == tx, f"mosi mismatch: {slave_rx} != {tx}"

    # Expected cycle count:
    # initial cs_n=0, sck=0: hp
    # per word * 16 bits * 2 * hp
    # trailing cs_n=0, sck=0: hp
    # trailing cs_n=1, sck=0: hp
    expected_cycles = hp + len(tx) * 16 * 2 * hp + 2 * hp
    assert len(trace) == expected_cycles, f"cycles {len(trace)} != {expected_cycles}"

    # Verify ui_hi and uio_in preserved on every cycle
    for ui, uio in trace:
        assert (ui >> 3) == (ui_hi & 0x1F), f"ui_hi corrupted: {ui:#x}"
        assert uio == uio_in, f"uio_in corrupted: {uio:#x}"

    # First hp cycles: cs_n=0, sck=0, mosi=MSB of tx[0]
    for i in range(hp):
        ui = trace[i][0]
        assert (ui & 1) == 0 and ((ui >> 1) & 1) == 0 and ((ui >> 2) & 1) == ((tx[0] >> 15) & 1)

    # Last 2*hp cycles: hp of cs_n=0,sck=0 then hp of cs_n=1,sck=0
    for i in range(expected_cycles - 2 * hp, expected_cycles - hp):
        ui = trace[i][0]
        assert (ui & 1) == 0 and ((ui >> 1) & 1) == 0
    for i in range(expected_cycles - hp, expected_cycles):
        ui = trace[i][0]
        assert (ui & 1) == 1 and ((ui >> 1) & 1) == 0

    # Random multi-word run with various half_period
    rng = random.Random(303)
    for hp in (4, 5, 8):
        n = rng.randint(1, 8)
        tx = [rng.randint(0, 0xFFFF) for _ in range(n)]
        miso_exp = [rng.randint(0, 0xFFFF) for _ in range(n)]
        step_fn, trace, slave_rx = _make_spi_slave(miso_exp)
        got = loader.run_spi_on_step(step_fn, tx, half_period=hp, ui_hi=0x1F, uio_in=0x55)
        assert got == miso_exp, f"hp={hp}: miso {got} != {miso_exp}"
        assert slave_rx == tx, f"hp={hp}: mosi {slave_rx} != {tx}"


def test_promise_4_chronos_driver():
    calls = []
    status_val = 0x42
    read_data = [0x1234, 0x5678, 0x9ABC, 0xDEF0]

    def xfer_words(tx_words):
        calls.append(list(tx_words))
        cmd = tx_words[0]
        is_write = bool((cmd >> 15) & 1)
        if is_write:
            return [0xC100 | status_val] + [0] * (len(tx_words) - 1)
        count = len(tx_words) - 2
        return [0xC100 | status_val, 0] + [read_data[i % len(read_data)] for i in range(count)]

    drv = loader.ChronosDriver(xfer_words)

    # read_chip_id
    calls.clear()
    cid = drv.read_chip_id()
    assert cid == read_data[0]
    assert calls[-1] == loader.encode_read(loader.REG_GLOBAL, loader.GLOBAL_CHIP_ID, 1)

    # read_global / write_global
    calls.clear()
    assert drv.read_global(0xB) == read_data[0]
    assert calls[-1] == loader.encode_read(loader.REG_GLOBAL, 0xB, 1)
    assert drv.write_global(0x3, 0xCAFE) == status_val
    assert calls[-1] == loader.encode_write(loader.REG_GLOBAL, 0x3, [0xCAFE])

    # read_csr / write_csr
    calls.clear()
    assert drv.read_csr(2, 15) == read_data[0]
    assert calls[-1] == loader.encode_read(loader.REG_CSR, (2 << 10) | 15, 1)
    assert drv.write_csr(3, 0, 0x55AA) == status_val
    assert calls[-1] == loader.encode_write(loader.REG_CSR, (3 << 10) | 0, [0x55AA])

    check_raises_value_error(lambda: drv.read_csr(-1, 0), "read_csr lane=-1")
    check_raises_value_error(lambda: drv.read_csr(4, 0), "read_csr lane=4")
    check_raises_value_error(lambda: drv.read_csr(0, -1), "read_csr csr=-1")
    check_raises_value_error(lambda: drv.read_csr(0, 16), "read_csr csr=16")
    check_raises_value_error(lambda: drv.write_csr(4, 0, 0), "write_csr lane=4")
    check_raises_value_error(lambda: drv.write_csr(0, 16, 0), "write_csr csr=16")

    # write_pkt / read_pkt
    calls.clear()
    assert drv.write_pkt(0, [0x1111, 0x2222]) == status_val
    assert calls[-1] == loader.encode_write(loader.REG_PKT, 0, [0x1111, 0x2222])
    assert drv.read_pkt(510, 2) == read_data[:2]
    assert calls[-1] == loader.encode_read(loader.REG_PKT, 510, 2)

    check_raises_value_error(lambda: drv.write_pkt(-1, [1]), "write_pkt addr=-1")
    check_raises_value_error(lambda: drv.write_pkt(512, [1]), "write_pkt addr=512")
    check_raises_value_error(lambda: drv.read_pkt(-1, 1), "read_pkt addr=-1")
    check_raises_value_error(lambda: drv.read_pkt(512, 1), "read_pkt addr=512")

    # load_lane
    calls.clear()
    prog = [0x0102, 0x0304, 0x0506]
    drv.load_lane(2, prog, start_pc=7)
    assert len(calls) == 3, f"expected 3 transfers for load_lane, got {len(calls)}"
    assert calls[0] == loader.encode_write(loader.REG_GLOBAL, loader.GLOBAL_LANE_RESET, [1 << 2])
    assert calls[1] == loader.encode_write(loader.REG_IMEM_BASE + 2, 0, prog)
    assert calls[2] == loader.encode_write(loader.REG_GLOBAL, loader.GLOBAL_LANE_PC_BASE + 2, [7])

    check_raises_value_error(lambda: drv.load_lane(-1, [1]), "load_lane lane=-1")
    check_raises_value_error(lambda: drv.load_lane(4, [1]), "load_lane lane=4")
    check_raises_value_error(lambda: drv.load_lane(0, []), "load_lane empty words")
    check_raises_value_error(lambda: drv.load_lane(0, [0] * 513), "load_lane len=513")
    check_raises_value_error(lambda: drv.load_lane(0, [1], start_pc=-1), "load_lane start_pc=-1")
    check_raises_value_error(lambda: drv.load_lane(0, [1], start_pc=512), "load_lane start_pc=512")

    # start_lanes / stop_lanes / reset_lanes
    calls.clear()
    assert drv.start_lanes(0x5) == status_val
    assert calls[-1] == loader.encode_write(loader.REG_GLOBAL, loader.GLOBAL_LANE_RUN, [0x5])
    assert drv.stop_lanes(0xA) == status_val
    assert calls[-1][0] == loader.spi_cmd(True, loader.REG_GLOBAL, loader.GLOBAL_LANE_RUN)
    assert drv.reset_lanes(0xF) == status_val
    assert calls[-1] == loader.encode_write(loader.REG_GLOBAL, loader.GLOBAL_LANE_RESET, [0xF])

    # configure_pipe
    calls.clear()
    assert drv.configure_pipe([3, 2, 1, 0], loopback_mask=0x5A) == status_val
    expected_pipe = (0x5A << 8) | (0 << 6) | (1 << 4) | (2 << 2) | 3
    assert calls[-1] == loader.encode_write(loader.REG_GLOBAL, loader.GLOBAL_PIPE_CFG, [expected_pipe])
    check_raises_value_error(lambda: drv.configure_pipe([0, 1, 2]), "configure_pipe len=3")
    check_raises_value_error(lambda: drv.configure_pipe([0, 1, 2, 4]), "configure_pipe dst=4")
    check_raises_value_error(lambda: drv.configure_pipe([-1, 0, 0, 0]), "configure_pipe dst=-1")

    # configure_irq
    calls.clear()
    assert drv.configure_irq(0xAB, clear_sw_mask=0x5) == status_val
    expected_irq = (0x5 << 8) | 0xAB
    assert calls[-1] == loader.encode_write(loader.REG_GLOBAL, loader.GLOBAL_IRQ_CTRL, [expected_irq])


def test_promise_5_end_to_end():
    """End-to-end test driving ChronosDriver through run_spi_on_step against a mock SPI slave."""
    state = {
        "prev_cs": 1,
        "prev_sck": 0,
        "word_idx": 0,
        "bit_idx": 15,
        "cur_rx": 0,
        "miso_bit": 0,
        "is_write": False,
        "region": 0,
        "addr": 0,
        "miso_shift": 0,
        "global_regs": {loader.GLOBAL_CHIP_ID: 0xC101, loader.GLOBAL_LANE_RUN: 0},
        "csr": {},
        "pkt": {},
        "imem": {0: {}, 1: {}, 2: {}, 3: {}},
    }

    def read_mem(region, addr):
        if region == loader.REG_GLOBAL:
            return state["global_regs"].get(addr, 0) & 0xFFFF
        if region == loader.REG_CSR:
            return state["csr"].get(addr, 0) & 0xFFFF
        if region == loader.REG_PKT:
            return state["pkt"].get(addr, 0) & 0xFFFF
        if 4 <= region <= 7:
            return state["imem"][region - 4].get(addr, 0) & 0xFFFF
        return 0

    def write_mem(region, addr, val):
        val &= 0xFFFF
        if region == loader.REG_GLOBAL:
            state["global_regs"][addr] = val
        elif region == loader.REG_CSR:
            state["csr"][addr] = val
        elif region == loader.REG_PKT:
            state["pkt"][addr] = val
        elif 4 <= region <= 7:
            state["imem"][region - 4][addr] = val

    def step_fn(ui_in, uio_in):
        cs_n = ui_in & 1
        sck = (ui_in >> 1) & 1
        mosi = (ui_in >> 2) & 1

        if state["prev_cs"] == 1 and cs_n == 0:
            state["word_idx"] = 0
            state["bit_idx"] = 15
            state["cur_rx"] = 0
            state["miso_shift"] = 0xC107
            state["miso_bit"] = (state["miso_shift"] >> 15) & 1
        elif cs_n == 0:
            if state["prev_sck"] == 0 and sck == 1:
                state["cur_rx"] = (state["cur_rx"] << 1) | mosi
                if state["bit_idx"] == 0:
                    w = state["cur_rx"] & 0xFFFF
                    if state["word_idx"] == 0:
                        state["is_write"] = bool((w >> 15) & 1)
                        state["region"] = (w >> 12) & 7
                        state["addr"] = w & 0xFFF
                    elif state["is_write"]:
                        write_mem(state["region"], state["addr"], w)
                        state["addr"] = (state["addr"] + 1) & 0xFFF
                    state["cur_rx"] = 0
                    state["word_idx"] += 1
                    state["bit_idx"] = 15
                else:
                    state["bit_idx"] -= 1
            elif state["prev_sck"] == 1 and sck == 0:
                if state["word_idx"] == 0:
                    state["miso_shift"] = 0xC107
                elif state["word_idx"] >= 2 and not state["is_write"]:
                    raddr = (state["addr"] + (state["word_idx"] - 2)) & 0xFFF
                    state["miso_shift"] = read_mem(state["region"], raddr)
                else:
                    state["miso_shift"] = 0
                state["miso_bit"] = (state["miso_shift"] >> state["bit_idx"]) & 1
        else:
            state["miso_bit"] = 0

        state["prev_cs"] = cs_n
        state["prev_sck"] = sck
        return (state["miso_bit"], 0, 0)

    drv = loader.ChronosDriver(lambda tx: loader.run_spi_on_step(step_fn, tx, half_period=4))

    assert drv.read_chip_id() == 0xC101
    assert drv.write_global(loader.GLOBAL_IRQ_CTRL, 0x05AA) == 0x07
    assert drv.read_global(loader.GLOBAL_IRQ_CTRL) == 0x05AA

    assert drv.write_csr(1, 5, 0x1234) == 0x07
    assert drv.read_csr(1, 5) == 0x1234

    pkt_words = [0x1111, 0x2222, 0x3333, 0x4444]
    assert drv.write_pkt(10, pkt_words) == 0x07
    assert drv.read_pkt(10, 4) == pkt_words

    imem_words = [0x0100, 0x0200, 0x0300]
    drv.load_lane(0, imem_words, start_pc=12)
    assert state["global_regs"][loader.GLOBAL_LANE_PC_BASE + 0] == 12
    assert [state["imem"][0][i] for i in range(3)] == imem_words


def main():
    tests = [
        ("promise_1_spi_cmd", test_promise_1_spi_cmd),
        ("promise_2_encode_decode", test_promise_2_encode_decode),
        ("promise_3_run_spi_on_step", test_promise_3_run_spi_on_step),
        ("promise_4_chronos_driver", test_promise_4_chronos_driver),
        ("promise_5_end_to_end", test_promise_5_end_to_end),
    ]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print(f"PASS {name}")
        except Exception as e:
            failed += 1
            print(f"FAIL {name}: {e}")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
