import random

from assembler import CSR_NAMES, assemble
from chip_board import Chip
from loader import (
    GLOBAL_LANE_PC_BASE,
    GLOBAL_LANE_RUN,
    ChronosDriver,
    run_spi_on_step,
)

SYS_CLK_HZ = 60_000_000
DPLL_1M = 0x01E0      # PERIOD=30, FRAC=0 -> 1.000 Mbaud at 60 MHz
BAUD_1M = 1_000_000
DPLL_115200 = 0x1047  # PERIOD=260, FRAC=7 -> ~115191 baud at 60 MHz
BAUD_115200 = 115_200

# ui_in[3] = 1 (UART RX idle high), ui_in[7:4] = 0, ui_in[0] = 1 (CS_N idle high)
UI_HI_IDLE = 1
UI_IN_IDLE = (UI_HI_IDLE << 3) | 0x01

CSR_PIN_MAP = CSR_NAMES["PIN_MAP"]
CSR_PIN_OUT = CSR_NAMES["PIN_OUT"]
CSR_DPLL_CFG = CSR_NAMES["DPLL_CFG"]
CSR_PHY_CFG = CSR_NAMES["PHY_CFG"]
CSR_STUFF_CFG = CSR_NAMES["STUFF_CFG"]
CSR_PHY_CTRL = CSR_NAMES["PHY_CTRL"]


def load_fw():
    with open("fw/uart.s", "r", encoding="utf-8") as f:
        src = f.read()
    return assemble(src)


def new_chip_and_driver(half_period=4):
    chip = Chip()
    chip.reset(ui_in=UI_IN_IDLE, uio_in=0)
    chip.step(4)

    def step_fn(ui_in, uio_in):
        chip.set(ui_in=ui_in, uio_in=uio_in)
        chip.step(1)
        return (chip.uo_out if (ui_in & 0x02) else 0, chip.uio_out, chip.uio_oe)

    def xfer(tx_words):
        return run_spi_on_step(
            step_fn,
            tx_words,
            half_period=half_period,
            ui_hi=UI_HI_IDLE,
            uio_in=0,
        )

    drv = ChronosDriver(xfer)
    return chip, drv


def setup_run(drv, dpll_cfg, tx_words, rx_count, sentinel_addr=None):
    drv.write_pkt(0, [dpll_cfg, len(tx_words), rx_count])
    if tx_words:
        drv.write_pkt(16, tx_words)
    if sentinel_addr is not None:
        drv.write_pkt(sentinel_addr, [0xDEAD])


def wait_halt(chip, drv, max_steps=20000, poll_gap=100):
    start = chip.cycle
    status = drv.read_global(GLOBAL_LANE_RUN)
    if (status & 0x0010) and not (status & 0x0001):
        return True, status
    while (chip.cycle - start) < max_steps:
        chip.step(poll_gap)
        status = drv.read_global(GLOBAL_LANE_RUN)
        if (status & 0x0010) and not (status & 0x0001):
            return True, status
    return False, status


def check_no_falling_after_high(edges):
    seen_high = False
    for ns, lvl in edges:
        if lvl == 1:
            seen_high = True
        elif seen_high and lvl == 0:
            return False, f"unexpected falling edge on uio_out[0] at {ns} ns"
    if not seen_high:
        return False, "uio_out[0] never rose to idle high (1)"
    return True, ""


def is_harness_ask_bug(exc):
    return isinstance(exc, TypeError) and "_ask" in str(exc)


def drive_uart_rx_raw(chip, data, baud):
    bit_cycles = SYS_CLK_HZ / float(baud)
    start = chip.cycle
    idx = 0
    for b in data:
        byte_val = b & 0xFF
        bits = [0] + [(byte_val >> k) & 1 for k in range(8)] + [1]
        for bit in bits:
            chip.set(ui_in=((bit & 1) << 3) | 0x01)
            idx += 1
            nxt = start + round(idx * bit_cycles)
            rem = nxt - chip.cycle
            if rem > 0:
                chip.step(rem)
    chip.set(ui_in=UI_IN_IDLE)
    chip.step(int(round(bit_cycles)) + 16)


def drive_uart_frame_raw(chip, frame_bits_lsb_first, baud):
    bit_cycles = SYS_CLK_HZ / float(baud)
    start = chip.cycle
    for idx, bit in enumerate(frame_bits_lsb_first, start=1):
        chip.set(ui_in=((bit & 1) << 3) | 0x01)
        nxt = start + round(idx * bit_cycles)
        rem = nxt - chip.cycle
        if rem > 0:
            chip.step(rem)
    chip.set(ui_in=UI_IN_IDLE)
    chip.step(int(round(bit_cycles * 2)) + 16)


def send_uart_via_part(chip, u, data, baud):
    bit_cycles = SYS_CLK_HZ / float(baud)
    c0 = chip.cycle
    # Do not call u.finish(): avoid the known _ask(..., what=...) bug in finish().
    u.send(list(data))
    elapsed = chip.cycle - c0
    # Allow up to 11.5 bits/byte + 3% rough-board clock skew + startup margin
    # if u.send() is non-blocking and queues the frames for chip.step().
    target = int(len(data) * 11.5 * bit_cycles * 1.03) + 400
    if elapsed < target:
        chip.step(target - elapsed)


def make_tx_only_uart(chip, baud):
    try:
        return chip.uart(tx="uio[0]", baud=baud)
    except (TypeError, ValueError):
        return chip.uart(rx="ui_in[3]", tx="uio[0]", baud=baud)


def p1_assemble():
    try:
        words1 = load_fw()
        if not isinstance(words1, list) or len(words1) == 0:
            print(f"FAIL p1 empty or invalid assembly output: {words1!r}")
            return
        if len(words1) > 128:
            print(f"FAIL p1 too large: {len(words1)} instructions > 128")
            return
        for i, w in enumerate(words1):
            if not isinstance(w, int) or not (0 <= w <= 0xFFFF):
                print(f"FAIL p1 invalid word at index {i}: {w!r}")
                return
        words2 = load_fw()
        if words2 != words1:
            print("FAIL p1 non-deterministic assemble() output on repeated call")
            return
        print(f"PASS p1 ({len(words1)} instructions)")
    except Exception as e:
        print(f"FAIL p1 {e!r}")


def p2_config():
    try:
        prog = load_fw()
        chip, drv = new_chip_and_driver()
        drv.load_lane(0, prog, start_pc=0)

        for idx, dpll_cfg in enumerate((DPLL_1M, DPLL_115200, 0x0235)):
            if idx > 0:
                drv.reset_lanes(0x1)
                drv.write_global(GLOBAL_LANE_PC_BASE, 0)
            setup_run(drv, dpll_cfg, [], 0, sentinel_addr=32)
            edge_base = len(chip.edges("uio_out[0]"))
            drv.start_lanes(0x1)
            halted, status = wait_halt(chip, drv, max_steps=4000, poll_gap=50)
            if not halted:
                print(f"FAIL p2 cfg=0x{dpll_cfg:04x} did not halt, status=0x{status:04x}")
                return

            pin_map = drv.read_csr(0, CSR_PIN_MAP)
            pin_out = drv.read_csr(0, CSR_PIN_OUT)
            got_dpll = drv.read_csr(0, CSR_DPLL_CFG)
            if pin_map != 0x0800:
                print(f"FAIL p2 cfg=0x{dpll_cfg:04x} PIN_MAP=0x{pin_map:04x}, expected 0x0800")
                return
            if pin_out != 0x0011:
                print(f"FAIL p2 cfg=0x{dpll_cfg:04x} PIN_OUT=0x{pin_out:04x}, expected 0x0011")
                return
            if got_dpll != dpll_cfg:
                print(f"FAIL p2 cfg=0x{dpll_cfg:04x} DPLL_CFG=0x{got_dpll:04x}, expected 0x{dpll_cfg:04x}")
                return

            sentinel = drv.read_pkt(32, 1)[0]
            if sentinel != 0xDEAD:
                print(f"FAIL p2 cfg=0x{dpll_cfg:04x} RX sentinel modified: 0x{sentinel:04x}")
                return

            tx_lvl = chip.bit("uio_out[0]")
            tx_oe = chip.bit("uio_oe[0]")
            if tx_lvl != 1 or tx_oe != 1:
                print(f"FAIL p2 cfg=0x{dpll_cfg:04x} idle pin uio_out[0]={tx_lvl} uio_oe[0]={tx_oe}")
                return

            ok, why = check_no_falling_after_high(chip.edges("uio_out[0]")[edge_base:])
            if not ok:
                print(f"FAIL p2 cfg=0x{dpll_cfg:04x} {why}")
                return

        print("PASS p2")
    except Exception as e:
        print(f"FAIL p2 {e!r}")


def p3_tx():
    try:
        prog = load_fw()
        rng = random.Random(202601)
        tx16 = [0x00, 0xFF, 0x55, 0xA5, 0x01, 0x80] + [rng.randrange(256) for _ in range(10)]

        # (label, dpll_cfg, baud, pkt_tx_words, expected_bytes, poll_gap)
        cases = [
            ("1M-single-masked", DPLL_1M, BAUD_1M, [0xFFA5], [0xA5], 50),
            ("1M-16byte", DPLL_1M, BAUD_1M, tx16, tx16, 100),
            ("1M-zero", DPLL_1M, BAUD_1M, [], [], 50),
            ("115200-4byte", DPLL_115200, BAUD_115200, [0x00, 0xFF, 0x55, 0xA5], [0x00, 0xFF, 0x55, 0xA5], 200),
        ]

        for label, dpll_cfg, baud, pkt_tx, expected, poll_gap in cases:
            chip, drv = new_chip_and_driver()
            drv.load_lane(0, prog, start_pc=0)
            setup_run(drv, dpll_cfg, pkt_tx, 0, sentinel_addr=32)
            u = chip.uart(rx="ui_in[3]", tx="uio[0]", baud=baud)
            edge_base = len(chip.edges("uio_out[0]"))

            drv.start_lanes(0x1)
            if expected:
                if not u.wait(len(expected)):
                    print(f"FAIL p3 {label} TX wait timeout, got {[hex(b) for b in u.data]}")
                    return
                got = list(u.data)
                if got != expected:
                    print(f"FAIL p3 {label} mismatch: got {[hex(b) for b in got]}, expected {[hex(b) for b in expected]}")
                    return

            halted, status = wait_halt(chip, drv, max_steps=10000, poll_gap=poll_gap)
            if not halted:
                print(f"FAIL p3 {label} did not halt, status=0x{status:04x}")
                return

            chip.step(200)
            if len(u.data) != len(expected):
                print(f"FAIL p3 {label} unexpected extra TX bytes: {[hex(b) for b in u.data]}")
                return

            if not expected:
                ok, why = check_no_falling_after_high(chip.edges("uio_out[0]")[edge_base:])
                if not ok:
                    print(f"FAIL p3 {label} {why}")
                    return
            else:
                phy_cfg = drv.read_csr(0, CSR_PHY_CFG)
                stuff_cfg = drv.read_csr(0, CSR_STUFF_CFG)
                phy_ctrl = drv.read_csr(0, CSR_PHY_CTRL)
                if phy_cfg != 0x0080:
                    print(f"FAIL p3 {label} PHY_CFG=0x{phy_cfg:04x}, expected 0x0080")
                    return
                if stuff_cfg != 0x0090:
                    print(f"FAIL p3 {label} STUFF_CFG=0x{stuff_cfg:04x}, expected 0x0090")
                    return
                if (phy_ctrl & 0x0007) != 0 or (phy_ctrl & 0x0010) == 0:
                    print(f"FAIL p3 {label} PHY_CTRL=0x{phy_ctrl:04x} (expected TX_EN=0, RX_EN=0, TX_BUSY=0, TX_EMPTY=1)")
                    return

            if drv.read_csr(0, CSR_DPLL_CFG) != dpll_cfg:
                print(f"FAIL p3 {label} DPLL_CFG changed from 0x{dpll_cfg:04x}")
                return
            if drv.read_pkt(32, 1)[0] != 0xDEAD:
                print(f"FAIL p3 {label} RX sentinel overwritten during TX-only run")
                return
            if chip.bit("uio_out[0]") != 1 or chip.bit("uio_oe[0]") != 1:
                print(f"FAIL p3 {label} idle pin wrong: out={chip.bit('uio_out[0]')} oe={chip.bit('uio_oe[0]')}")
                return

        print("PASS p3")
    except Exception as e:
        print(f"FAIL p3 {e!r}")


def _run_rx_case(prog, dpll_cfg, baud, rx_bytes, poll_gap, force_raw=False):
    chip, drv = new_chip_and_driver()
    drv.load_lane(0, prog, start_pc=0)
    sentinel_addr = 32 + len(rx_bytes)
    setup_run(drv, dpll_cfg, [], len(rx_bytes), sentinel_addr=sentinel_addr)

    u = None if force_raw else chip.uart(rx="ui_in[3]", tx="uio[0]", baud=baud)
    drv.start_lanes(0x1)
    # Give Lane 0 time to configure CSRs and enter WAITEV P2, FALL.
    chip.step(120)

    if force_raw:
        drive_uart_rx_raw(chip, rx_bytes, baud)
    else:
        try:
            send_uart_via_part(chip, u, rx_bytes, baud)
        except TypeError as e:
            if is_harness_ask_bug(e):
                return _run_rx_case(prog, dpll_cfg, baud, rx_bytes, poll_gap, force_raw=True)
            raise

    halted, status = wait_halt(chip, drv, max_steps=10000, poll_gap=poll_gap)
    if not halted:
        return False, f"did not halt, status=0x{status:04x}"

    got = drv.read_pkt(32, len(rx_bytes))
    expected = [0x0100 | b for b in rx_bytes]
    if got != expected:
        return False, f"RX mismatch: got {[hex(x) for x in got]}, expected {[hex(x) for x in expected]}"

    sentinel = drv.read_pkt(sentinel_addr, 1)[0]
    if sentinel != 0xDEAD:
        return False, f"sentinel PKT[{sentinel_addr}] modified: 0x{sentinel:04x}"

    phy_cfg = drv.read_csr(0, CSR_PHY_CFG)
    stuff_cfg = drv.read_csr(0, CSR_STUFF_CFG)
    phy_ctrl = drv.read_csr(0, CSR_PHY_CTRL)
    if phy_cfg != 0x00A0:
        return False, f"PHY_CFG=0x{phy_cfg:04x}, expected 0x00A0"
    if stuff_cfg != 0x0090:
        return False, f"STUFF_CFG=0x{stuff_cfg:04x}, expected 0x0090"
    if (phy_ctrl & 0x0007) != 0 or (phy_ctrl & 0x0020) == 0:
        return False, f"PHY_CTRL=0x{phy_ctrl:04x} (expected TX_EN=0, RX_EN=0, TX_BUSY=0, RX_EMPTY=1)"
    if chip.bit("uio_out[0]") != 1 or chip.bit("uio_oe[0]") != 1:
        return False, f"idle pin wrong: out={chip.bit('uio_out[0]')} oe={chip.bit('uio_oe[0]')}"
    return True, ""


def p4_rx():
    try:
        prog = load_fw()
        rng = random.Random(202602)
        rx16 = [0x00, 0xFF, 0x55, 0xA5, 0x01, 0x80] + [rng.randrange(256) for _ in range(10)]

        cases = [
            ("1M-single", DPLL_1M, BAUD_1M, [0xA5], 50),
            ("1M-16byte", DPLL_1M, BAUD_1M, rx16, 100),
            ("115200-4byte", DPLL_115200, BAUD_115200, [0x00, 0xFF, 0x55, 0xA5], 200),
        ]
        for label, dpll_cfg, baud, rx_bytes, poll_gap in cases:
            ok, why = _run_rx_case(prog, dpll_cfg, baud, rx_bytes, poll_gap)
            if not ok:
                print(f"FAIL p4 {label} {why}")
                return

        # Framing error check: stop bit = 0 with data = 0x3C must store 0x003C (bit[8] = 0).
        chip, drv = new_chip_and_driver()
        drv.load_lane(0, prog, start_pc=0)
        setup_run(drv, DPLL_1M, [], 1, sentinel_addr=33)
        drv.start_lanes(0x1)
        chip.step(120)
        bad_bits = [0] + [(0x3C >> k) & 1 for k in range(8)] + [0]
        drive_uart_frame_raw(chip, bad_bits, BAUD_1M)
        halted, status = wait_halt(chip, drv, max_steps=5000, poll_gap=50)
        if not halted:
            print(f"FAIL p4 framing-err did not halt, status=0x{status:04x}")
            return
        got_bad = drv.read_pkt(32, 1)[0]
        if got_bad != 0x003C:
            print(f"FAIL p4 framing-err expected 0x003c (stop bit 0), got 0x{got_bad:04x}")
            return
        if drv.read_pkt(33, 1)[0] != 0xDEAD:
            print("FAIL p4 framing-err sentinel overwritten")
            return

        print("PASS p4")
    except Exception as e:
        print(f"FAIL p4 {e!r}")


def _verify_halted_idle(chip, drv, label):
    halted, status = wait_halt(chip, drv, max_steps=10000, poll_gap=50)
    if not halted:
        return False, f"{label} did not halt, status=0x{status:04x}"
    if chip.bit("uo_out[1]") != 1:
        return False, f"{label} HOST_IRQ uo_out[1] != 1 after HALT (status=0x{status:04x})"
    if chip.bit("uio_out[0]") != 1 or chip.bit("uio_oe[0]") != 1:
        return False, f"{label} pin not idle high after HALT: out={chip.bit('uio_out[0]')} oe={chip.bit('uio_oe[0]')}"
    phy_ctrl = drv.read_csr(0, CSR_PHY_CTRL)
    if (phy_ctrl & 0x0007) != 0:
        return False, f"{label} PHY_CTRL=0x{phy_ctrl:04x} after HALT"

    chip.step(200)
    status2 = drv.read_global(GLOBAL_LANE_RUN)
    if not ((status2 & 0x0010) and not (status2 & 0x0001)):
        return False, f"{label} lane did not remain halted, status=0x{status2:04x}"
    if chip.bit("uio_out[0]") != 1 or chip.bit("uio_oe[0]") != 1:
        return False, f"{label} pin drifted after HALT: out={chip.bit('uio_out[0]')} oe={chip.bit('uio_oe[0]')}"
    return True, ""


def p5_halt_and_idle():
    try:
        prog = load_fw()

        # Case 1 & 2: 0+0, then reset_lanes and re-run 2+0 (no uart attached across reset).
        chip, drv = new_chip_and_driver()
        drv.load_lane(0, prog, start_pc=0)

        drv.configure_irq(0x01, clear_sw_mask=0x01)
        if chip.bit("uo_out[1]") != 0:
            print("FAIL p5 0+0 HOST_IRQ did not clear before start")
            return
        setup_run(drv, DPLL_1M, [], 0)
        drv.start_lanes(0x1)
        ok, why = _verify_halted_idle(chip, drv, "0+0")
        if not ok:
            print(f"FAIL p5 {why}")
            return

        drv.reset_lanes(0x1)
        drv.write_global(GLOBAL_LANE_PC_BASE, 0)
        drv.configure_irq(0x01, clear_sw_mask=0x01)
        if chip.bit("uo_out[1]") != 0:
            print("FAIL p5 2+0 HOST_IRQ did not clear before restart")
            return
        setup_run(drv, DPLL_1M, [0x55, 0xA5], 0)
        drv.start_lanes(0x1)
        ok, why = _verify_halted_idle(chip, drv, "2+0")
        if not ok:
            print(f"FAIL p5 {why}")
            return

        # Case 3 (0+2) and Case 4 (2+2) at 1 Mbaud.
        for label, tx_bytes, rx_bytes in (
            ("0+2", [], [0x00, 0xFF]),
            ("2+2", [0x55, 0xA5], [0xA5, 0x55]),
        ):
            ok, why = _run_combined_case(prog, DPLL_1M, BAUD_1M, tx_bytes, rx_bytes, 50, check_irq=True)
            if not ok:
                print(f"FAIL p5 {label} {why}")
                return

        print("PASS p5")
    except Exception as e:
        print(f"FAIL p5 {e!r}")


def _run_combined_case(prog, dpll_cfg, baud, tx_bytes, rx_bytes, poll_gap, check_irq=False, force_raw=False):
    chip, drv = new_chip_and_driver()
    drv.load_lane(0, prog, start_pc=0)
    if check_irq:
        drv.configure_irq(0x01, clear_sw_mask=0x01)
    sentinel_addr = 32 + len(rx_bytes)
    setup_run(drv, dpll_cfg, tx_bytes, len(rx_bytes), sentinel_addr=sentinel_addr)

    u = make_tx_only_uart(chip, baud) if force_raw else chip.uart(rx="ui_in[3]", tx="uio[0]", baud=baud)
    bit_cycles = SYS_CLK_HZ / float(baud)
    start_cycle = chip.cycle
    drv.start_lanes(0x1)

    if tx_bytes:
        if not u.wait(len(tx_bytes)):
            return False, f"TX timeout, got {[hex(b) for b in u.data]}"
        if list(u.data) != tx_bytes:
            return False, f"TX mismatch: got {[hex(b) for b in u.data]}, expected {[hex(b) for b in tx_bytes]}"
        # Allow second half of last TX stop bit plus RX setup before RX start edge.
        chip.step(int(bit_cycles * 1.05) + 250)
    else:
        chip.step(120)

    if rx_bytes:
        if force_raw:
            drive_uart_rx_raw(chip, rx_bytes, baud)
        else:
            try:
                send_uart_via_part(chip, u, rx_bytes, baud)
            except TypeError as e:
                if is_harness_ask_bug(e):
                    return _run_combined_case(
                        prog, dpll_cfg, baud, tx_bytes, rx_bytes, poll_gap,
                        check_irq=check_irq, force_raw=True,
                    )
                raise

    halted, status = wait_halt(chip, drv, max_steps=15000, poll_gap=poll_gap)
    elapsed = chip.cycle - start_cycle
    if not halted:
        return False, f"did not halt, status=0x{status:04x} elapsed={elapsed}"

    if check_irq and chip.bit("uo_out[1]") != 1:
        return False, f"HOST_IRQ uo_out[1] != 1 after HALT (status=0x{status:04x})"
    if chip.bit("uio_out[0]") != 1 or chip.bit("uio_oe[0]") != 1:
        return False, f"pin not idle high after HALT: out={chip.bit('uio_out[0]')} oe={chip.bit('uio_oe[0]')}"

    if tx_bytes:
        got_tx_pkt = drv.read_pkt(16, len(tx_bytes))
        if [w & 0xFF for w in got_tx_pkt] != tx_bytes:
            return False, f"TX buffer PKT[16..] corrupted: {[hex(x) for x in got_tx_pkt]}"
    if rx_bytes:
        got_rx = drv.read_pkt(32, len(rx_bytes))
        exp_rx = [0x0100 | b for b in rx_bytes]
        if got_rx != exp_rx:
            return False, f"RX mismatch: got {[hex(x) for x in got_rx]}, expected {[hex(x) for x in exp_rx]}"
    if drv.read_pkt(sentinel_addr, 1)[0] != 0xDEAD:
        return False, f"sentinel PKT[{sentinel_addr}] modified"

    phy_ctrl = drv.read_csr(0, CSR_PHY_CTRL)
    if (phy_ctrl & 0x0007) != 0:
        return False, f"PHY_CTRL=0x{phy_ctrl:04x} after HALT"
    if len(u.data) != len(tx_bytes):
        return False, f"unexpected extra TX bytes: {[hex(b) for b in u.data]}"

    if check_irq:
        chip.step(200)
        status2 = drv.read_global(GLOBAL_LANE_RUN)
        if not ((status2 & 0x0010) and not (status2 & 0x0001)):
            return False, f"did not stay halted, status=0x{status2:04x}"
        if chip.bit("uio_out[0]") != 1 or chip.bit("uio_oe[0]") != 1:
            return False, f"pin drifted after HALT: out={chip.bit('uio_out[0]')} oe={chip.bit('uio_oe[0]')}"

    return True, (elapsed, chip.cycle)


def p6_combined():
    try:
        prog = load_fw()
        rng = random.Random(202603)
        tx_1m = [0x00, 0xFF, 0x55, 0xA5] + [rng.randrange(256) for _ in range(12)]
        rx_1m = [0xA5, 0x55, 0x00, 0xFF] + [rng.randrange(256) for _ in range(12)]

        ok, res1 = _run_combined_case(prog, DPLL_1M, BAUD_1M, tx_1m, rx_1m, poll_gap=100)
        if not ok:
            print(f"FAIL p6 1M {res1}")
            return
        elapsed_1m, total_1m = res1
        if total_1m >= 70000:
            print(f"FAIL p6 1M total cycle budget exceeded: {total_1m} >= 70000")
            return

        tx_slow = [0x00, 0xFF, 0x55, 0xA5]
        rx_slow = [0xA5, 0x55, 0x00, 0xFF]
        ok, res2 = _run_combined_case(prog, DPLL_115200, BAUD_115200, tx_slow, rx_slow, poll_gap=200)
        if not ok:
            print(f"FAIL p6 115200 {res2}")
            return
        elapsed_slow, total_slow = res2
        if total_slow >= 70000:
            print(f"FAIL p6 115200 cycle budget exceeded: run={elapsed_slow} total={total_slow} >= 70000")
            return

        print(f"PASS p6 (1M={elapsed_1m}/{total_1m} cycles, 115200={elapsed_slow}/{total_slow} cycles)")
    except Exception as e:
        print(f"FAIL p6 {e!r}")


def main():
    p1_assemble()
    p2_config()
    p3_tx()
    p4_rx()
    p5_halt_and_idle()
    p6_combined()


if __name__ == "__main__":
    main()
