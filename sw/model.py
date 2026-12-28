"""Cycle-accurate behavioral model of tt_um_chronos from docs/spec.md alone."""

from __future__ import annotations

import random

CYCLES = 6000
_DBG_P30_ACTIVE = False
_DBG_P30_DONE = False


def _mask(v: int, bits: int) -> int:
    return v & ((1 << bits) - 1)


def _bit_rev16(v: int) -> int:
    out = 0
    for i in range(16):
        if (v >> i) & 1:
            out |= 1 << (15 - i)
    return out


class _Fifo:
    """4-entry 16-bit FIFO."""

    def __init__(self) -> None:
        self.buf: list[int] = [0, 0, 0, 0]
        self.rd: int = 0
        self.wr: int = 0
        self.cnt: int = 0

    def reset(self) -> None:
        self.buf = [0, 0, 0, 0]
        self.rd = 0
        self.wr = 0
        self.cnt = 0

    @property
    def empty(self) -> bool:
        return self.cnt == 0

    @property
    def full(self) -> bool:
        return self.cnt == 4

    def peek(self) -> int:
        return self.buf[self.rd] if self.cnt > 0 else 0

    def push(self, val: int) -> bool:
        if self.cnt >= 4:
            return False
        self.buf[self.wr] = val & 0xFFFF
        self.wr = (self.wr + 1) & 3
        self.cnt += 1
        return True

    def pop(self) -> int:
        if self.cnt == 0:
            return 0
        val = self.buf[self.rd]
        self.rd = (self.rd + 1) & 3
        self.cnt -= 1
        return val


class _Lane:
    def __init__(self, idx: int) -> None:
        self.idx = idx
        self.imem: list[int] = [0] * 512
        self.tx_fifo = _Fifo()
        self.rx_fifo = _Fifo()
        self.reset_state()

    def reset_state(self) -> None:
        # Core architectural state
        self.pc = 0
        self.r = [0, 0, 0, 0]
        self.dl = 0
        self.stamp = 0
        self.flag_z = 0
        self.flag_c = 0
        self.flag_n = 0
        self.flag_late = 0
        self.sp = 0
        self.stack = [0, 0, 0, 0]
        self.trig_flag = 0
        self.halted_inst = 0

        # Pipeline state: explicit RTL FSM (0=HALT, 1=PREFETCH, 2=RUN).
        # Transitions are driven only by the pre-edge run_en in the
        # lane loop, never by flags set in _host_write, so a LANE_RUN
        # write coinciding with a soft-reset consumption (or a
        # repeated LANE_RUN write) cannot skip HALT->PREFETCH->RUN.
        self.state = 0
        self.prefetch = False
        self.start_pending = False
        self.reset_pending = False
        self._preserve_pinmap = False
        self.halt_capture_pending = False
        self.halt_pulse_pending = False
        self.inst_reg = 0
        self.stalling = False
        self.first_stall_cycle = False
        self.pkt_wait_read = False
        self.pkt_wait_write = False
        self.restart_suppress = False
        self.restart_suppress_until = -1
        self.restart_deferred_halt = False
        self.halt_stopped = False

        # CSRs
        self.pin_map = 0
        self.pin_out_val = 0  # [3:0]
        self.pin_out_oe = 0   # [3:0]
        self.rise_sticky = 0  # [3:0]
        self.fall_sticky = 0  # [3:0]
        self.pin_prev = 0     # [3:0]
        self.dpll_cfg = 0x0010
        self.phy_cfg = 0
        self.stuff_cfg = 0
        self.tx_en = 0
        self.rx_en = 0
        self.pipe_tx_en = 0
        self.pipe_rx_en = 0
        self.sync_hit = 0
        self.stuff_err = 0
        self.code_err = 0
        self.se0_det = 0
        self.rx_ovf = 0
        self.match_cfg = 0
        self.crc_poly = 0
        self.crc_state = 0

        # FIFOs
        self.tx_fifo.reset()
        self.rx_fifo.reset()

        # 1-cycle registered PHY pulses (cleared every cycle per lane_phy.v:407-413)
        self.rx_push_en = False
        self.rx_push_data = 0
        self.tx_crc_step_en = False
        self.tx_crc_step_bit = 0
        self.rx_crc_step_en = False
        self.rx_crc_step_bit = 0
        self.tx_pop_en = False

        # PHY state
        self._reset_phy()

    def _reset_phy(self) -> None:
        """Full (soft) reset of PHY datapath: matches lane_phy.v reset branch."""
        self.tx_cnt = 0
        self.tx_frac = 0
        self.tx_limit = 0
        self.tx_phase = 0
        self.tx_active = False
        self.tx_draining = False
        self.tx_first_bit = False; self.tx_first_suppress = False
        self.tx_sr = 0
        self.tx_bit_cnt = 0
        self.tx_run_cnt = 0
        self.tx_last_bit = 0
        self.tx_stuff_pend = False
        self.tx_nrzi_state = 0
        self.tx_out_val = 0
        self.tx_sclk_val = 0
        self.tx_pop_en = False
        self.tx_pending_load = False
        self.rx_skip_stuff = False

        self.rx_cnt = 0
        self.rx_frac = 0
        self.rx_limit = 0
        self.rx_phase = 0
        self.rx_prev = 0
        self.rx_nrzi_prev = 0
        self.rx_run_cnt = 0
        self.rx_last_bit = 0
        self.rx_bit_cnt = 0
        self.rx_sr = 0
        self.match_win = 0
        self.match_fill = 0
        self.rx_locked = False
        self.rx_h0 = 0

    def _crc_step_snap(self, din: int, stuff_cfg: int, crc_poly: int, crc_state: int) -> int:
        """CRC step using pre-edge snapshot parameters; returns new state."""
        din &= 1
        crc_dir = (stuff_cfg >> 8) & 1
        crc_width = (stuff_cfg >> 9) & 0x1F
        if crc_dir == 1:
            fb = (crc_state ^ din) & 1
            nxt = (crc_state >> 1) & 0x7FFFFFFF
            if fb:
                nxt ^= crc_poly
            return nxt & 0xFFFFFFFF
        fb = ((crc_state >> crc_width) ^ din) & 1
        wmask = 0xFFFFFFFF >> (31 - crc_width)
        nxt = (crc_state << 1) & 0xFFFFFFFF
        if fb:
            nxt ^= crc_poly
        return nxt & wmask

    def _crc_step(self, din: int) -> None:
        din &= 1
        crc_dir = (self.stuff_cfg >> 8) & 1
        crc_width = (self.stuff_cfg >> 9) & 0x1F
        if crc_dir == 1:
            fb = (self.crc_state ^ din) & 1
            nxt = (self.crc_state >> 1) & 0x7FFFFFFF
            if fb:
                nxt ^= self.crc_poly
            self.crc_state = nxt & 0xFFFFFFFF
        else:
            fb = ((self.crc_state >> crc_width) ^ din) & 1
            wmask = 0xFFFFFFFF >> (31 - crc_width)
            nxt = (self.crc_state << 1) & 0xFFFFFFFF
            if fb:
                nxt ^= self.crc_poly
            self.crc_state = nxt & wmask

    @property
    def tx_busy(self) -> int:
        return 1 if (self.tx_active or not self.tx_fifo.empty) else 0

    def pin_idx(self, j: int) -> int:
        return (self.pin_map >> (j * 4)) & 0xF

    def _get_phy_drive(self) -> tuple[int, int, int, int]:
        """Return (oe_mask, val_mask) override info for P0..P3.

        Registered tx_out_val / tx_sclk_val drive P0/P1 while tx_active
        (lane_phy.v pin-ownership block); idle P0 drives from PIN_OUT.
        """
        pin_drive = (self.phy_cfg >> 3) & 3
        force_se0 = (self.phy_cfg >> 15) & 1
        cpol = (self.phy_cfg >> 8) & 1

        ov_oe = 0
        ov_val = 0
        ov_mask = 0

        if pin_drive == 2 and force_se0:
            ov_mask = 3
            ov_oe = 3
            ov_val = 0
        elif self.tx_en and not self.tx_active:
            idle = self.pin_out_val & 1
            ov_mask = 1
            if pin_drive == 1:  # Open-drain
                ov_oe |= (0 if idle else 1)
            else:
                ov_oe |= 1
                ov_val |= idle
            if pin_drive == 2:
                ov_mask |= 2
                ov_oe |= 2
                ov_val |= (0 if idle else 2)
            elif pin_drive == 3:
                ov_mask |= 2
                ov_oe |= 2
                ov_val |= (cpol << 1)
        elif self.tx_en and self.tx_active:
            ov_mask = 1
            if pin_drive == 1:
                ov_oe |= (0 if (self.tx_out_val & 1) else 1)
            else:
                ov_oe |= 1
                ov_val |= self.tx_out_val & 1
            if pin_drive == 2:
                ov_mask |= 2
                ov_oe |= 2
                ov_val |= ((self.tx_out_val ^ 1) & 1) << 1
            elif pin_drive == 3:
                ov_mask |= 2
                ov_oe |= 2
                ov_val |= (self.tx_sclk_val & 1) << 1

        return ov_mask, ov_oe, ov_val

    def outputs(self) -> list[tuple[int, int, int]]:
        """Return list of (phys_pin, oe, val) for P0..P3."""
        ov_mask, ov_oe, ov_val = self._get_phy_drive()
        res = []
        for j in range(4):
            phys = self.pin_idx(j)
            if (ov_mask >> j) & 1:
                oe = (ov_oe >> j) & 1
                val = (ov_val >> j) & 1
            else:
                oe = (self.pin_out_oe >> j) & 1
                val = (self.pin_out_val >> j) & 1
            res.append((phys, oe, val))
        return res

    def read_csr(self, addr: int) -> int:
        a = addr & 0xF
        if a == 0:
            return self.pin_map
        if a == 1:
            return ((self.pin_out_oe & 0xF) << 4) | (self.pin_out_val & 0xF)
        if a == 2:
            # Caller supplies pin_level separately via read_csr_with_pins
            return ((self.fall_sticky & 0xF) << 8) | ((self.rise_sticky & 0xF) << 4)
        if a == 3:
            return self.dpll_cfg
        if a == 4:
            return self.phy_cfg
        if a == 5:
            return self.stuff_cfg & 0x7FFF
        if a == 6:
            return (
                ((self.rx_fifo.cnt & 7) << 13)
                | (self.flag_late << 12)
                | (self.rx_ovf << 11)
                | (self.se0_det << 10)
                | (self.code_err << 9)
                | (self.stuff_err << 8)
                | (self.sync_hit << 7)
                | ((1 if self.rx_fifo.full else 0) << 6)
                | ((1 if self.rx_fifo.empty else 0) << 5)
                | ((1 if self.tx_fifo.empty else 0) << 4)
                | ((1 if self.tx_fifo.full else 0) << 3)
                | (self.tx_busy << 2)
                | (self.rx_en << 1)
                | self.tx_en
            )
        if a == 7:
            return self.match_cfg
        if a == 8:
            return self.crc_poly & 0xFFFF
        if a == 9:
            return (self.crc_poly >> 16) & 0xFFFF
        if a == 10:
            return self.crc_state & 0xFFFF
        if a == 11:
            return (self.crc_state >> 16) & 0xFFFF
        if a == 12:
            return self.tx_fifo.cnt & 7
        if a == 13:
            return self.rx_fifo.pop()
        if a == 14:
            return self.dl & 0xFFFF
        if a == 15:
            return self.stamp & 0xFFFF
        return 0

    def read_csr_with_pins(self, addr: int, pin_level: int, pop_rx: bool = True) -> int:
        a = addr & 0xF
        if a == 2:
            return ((self.fall_sticky & 0xF) << 8) | ((self.rise_sticky & 0xF) << 4) | (pin_level & 0xF)
        if a == 13:
            return self.rx_fifo.pop() if pop_rx else self.rx_fifo.peek()
        return self.read_csr(a)

    def write_csr(self, addr: int, val: int) -> None:
        a = addr & 0xF
        v = val & 0xFFFF
        if a == 0:
            self.pin_map = v
        elif a == 1:
            self.pin_out_val = v & 0xF
            self.pin_out_oe = (v >> 4) & 0xF
        elif a == 2:
            self.rise_sticky &= ~((v >> 4) & 0xF)
            self.fall_sticky &= ~((v >> 8) & 0xF)
        elif a == 3:
            self.dpll_cfg = v
        elif a == 4:
            self.phy_cfg = v
        elif a == 5:
            self.stuff_cfg = v & 0x7FFF
        elif a == 6:
            # Only the held bits land here; PHY_RST / TX_FLUSH / RX_FLUSH /
            # CLR_ERR strobes are handled by Model.step around the PHY
            # engine (pre-edge snapshot semantics), not here.
            self.tx_en = v & 1
            self.rx_en = (v >> 1) & 1
            self.pipe_tx_en = (v >> 6) & 1
            self.pipe_rx_en = (v >> 7) & 1
        elif a == 7:
            self.match_cfg = v
        elif a == 8:
            self.crc_poly = (self.crc_poly & 0xFFFF0000) | v
        elif a == 9:
            self.crc_poly = (self.crc_poly & 0x0000FFFF) | (v << 16)
        elif a == 10:
            self.crc_state = (self.crc_state & 0xFFFF0000) | v
        elif a == 11:
            self.crc_state = (self.crc_state & 0x0000FFFF) | (v << 16)
        elif a == 12:
            self.tx_fifo.push(v)
        elif a == 13:
            self.rx_fifo.push(v)
        elif a == 14:
            self.dl = v


class Model:
    """Behavioral model of tt_um_chronos."""

    def __init__(self) -> None:
        self.lanes = [_Lane(i) for i in range(4)]
        self.pkt_sram = [0] * 512
        self.reset()

    _inst_no = 0
    def reset(self) -> None:
        global _DBG_P30_ACTIVE, _DBG_P30_DONE
        if _DBG_P30_ACTIVE:
            _DBG_P30_ACTIVE = False
            _DBG_P30_DONE = True
        self._step_n = 0
        self._last_crc_write = None
        self._s2_reset = False
        self._pm_applied = {}
        self._probe130 = False
        self._probe_log = []
        self._input_log = []
        self._last_pm = None
        self._reset_seen = False
        self._dbg_hw_n = 0
        self._p30 = False
        self._time_write_seen = False
        # TIME_NOW writes register time_wr_en in host_if on the
        # completing edge; pin_matrix loads time_now on the next edge.
        self._time_wr_queue: list[int] = []
        # Synchronizers: ui_in[0] resets to 1, others to 0
        self.ui_s1 = 0x01
        self.ui_s2 = 0x01
        self.uio_s1 = 0x00
        self.uio_s2 = 0x00

        # Readback registers
        self.loopback_val = 0xFF
        self.uo_rb = 0  # 3 bits for uo_out[4:2]

        # Global registers
        self.time_cnt = 0
        self.lane_run = 0
        self.pipe_cfg = 0
        self.irq_mask = 0
        self.irq_sticky = 0  # [3:0]

        # SPI state
        self.cs_n_prev = 1
        self.sck_prev = 0
        self.sck_prev_fall = 0
        self._fall_seen_rise = False
        self.bit_cnt = 0
        self.word_idx = 0
        self.rx_shift = 0
        self.tx_shift = 0
        self.next_tx_word = 0
        self.cmd_is_write = 0
        self.cmd_region = 0
        self.cur_addr = 0
        self.miso = 0

        # Stream router state
        self.rr_ptr = 0
        self.pkt_rd_pending = False
        self.pkt_rd_arming = False
        self.pkt_rd_ready = False
        self.pkt_wr_ack = False
        self.pkt_wr_ack_lane = 0
        self.pkt_rd_lane = 0
        self.pkt_rd_data = 0

        # Registered host-write pipeline (spec 3.4): writes accepted on a
        # completing SCK edge are consumed by their destination on the
        # following rising edge.
        self.pending_writes: list[tuple] = []
        # Deferred host region-1 CSR writes: registered on the
        # completing SCK edge, sampled by the lane on the following
        # rising edge.  Entries are (lane, csr, value); the reset
        # priority is evaluated at sampling time (reset_pending_pre
        # in the following step), not at the completing edge.
        self._deferred_csr: list[tuple] = []
        # Registered host-read pipeline (spec 3.4): global reads latch on
        # the request edge, lane-CSR reads capture on the following edge,
        # and Packet SRAM / IMEM reads capture two edges after the request
        # (snapshot on the first following edge, delivery on the second).
        # Entries: [kind, region, addr, stage, data] where kind is
        # "csr" or "sram".
        self._pending_reads: list[list] = []
        self._rx_pop_pending: list[bool] = [False] * 4
        self._rx_pop_armed: list[bool] = [False] * 4
        self._rx_pop_ready: list[bool] = [False] * 4
        self._prefetch_done: bool = False
        self._prefetch_count: int = 0
        self._read_initial_csr: int | None = None
        self._read_initial_addr: int | None = None

        for ln in self.lanes:
            ln.reset_state()

    def _pin_in(self) -> int:
        lb_en = (self.pipe_cfg >> 8) & 0xFF
        low = 0
        for k in range(8):
            if (lb_en >> k) & 1:
                bit = (self.loopback_val >> k) & 1
            else:
                bit = (self.uio_s2 >> k) & 1
            low |= bit << k
        mid = ((self.ui_s2 >> 3) & 0x1F) << 8
        high = (self.uo_rb & 0x7) << 13
        return low | mid | high

    def _lane_pin_level(self, ln: _Lane, pin_in: int) -> int:
        lvl = 0
        for j in range(4):
            idx = ln.pin_idx(j)
            lvl |= ((pin_in >> idx) & 1) << j
        return lvl

    def _compute_outputs(self) -> tuple[int, int, int]:
        # Resolve uio_out, uio_oe, uo_out[7:2]
        oe_any = [0] * 14
        low_any = [0] * 14
        high_any = [0] * 14
        for ln in self.lanes:
            for phys, oe, val in ln.outputs():
                if phys < 14 and oe:
                    oe_any[phys] = 1
                    if val == 0:
                        low_any[phys] = 1
                    else:
                        high_any[phys] = 1

        uio_oe = 0
        uio_out = 0
        for k in range(8):
            if oe_any[k]:
                uio_oe |= 1 << k
                if not low_any[k] and high_any[k]:
                    uio_out |= 1 << k

        uo_hi = 0
        for k in range(8, 14):
            if not low_any[k] and high_any[k]:
                uo_hi |= 1 << (k - 6)

        rx_ne = 0
        for i in range(4):
            if not self.lanes[i].rx_fifo.empty:
                rx_ne |= 1 << i
        irq_status = (rx_ne << 4) | (self.irq_sticky & 0xF)
        irq = 1 if (irq_status & self.irq_mask) != 0 else 0

        uo_out = uo_hi | (irq << 1) | (self.miso & 1)
        return uo_out & 0xFF, uio_out & 0xFF, uio_oe & 0xFF

    def _host_read(self, region: int, addr: int, pin_in: int) -> int:
        if region == 0:
            a = addr & 0xF
            if a == 0:
                rx_ne = 0
                tx_b = 0
                h = 0
                for i in range(4):
                    if not self.lanes[i].rx_fifo.empty:
                        rx_ne |= 1 << i
                    if self.lanes[i].tx_busy:
                        tx_b |= 1 << i
                    if self.lanes[i].halted_inst:
                        h |= 1 << i
                _rv = (rx_ne << 12) | (tx_b << 8) | (h << 4) | (self.lane_run & 0xF)
                return _rv
            if a == 1:
                return 0
            if a == 2:
                return self.pipe_cfg
            if a == 3:
                rx_ne = 0
                for i in range(4):
                    if not self.lanes[i].rx_fifo.empty:
                        rx_ne |= 1 << i
                irq_status = (rx_ne << 4) | (self.irq_sticky & 0xF)
                return (irq_status << 8) | (self.irq_mask & 0xFF)
            if 4 <= a <= 7:
                return self.lanes[a - 4].pc & 0x1FF
            if a == 8:
                # time_cnt is loaded on the edge after the completing
                # SCK edge (time_wr_en strobe), matching pin_matrix,
                # so it is exactly RTL time_now.
                return self.time_cnt & 0xFFFF
            if a == 9:
                return pin_in & 0xFFFF
            if a == 10:
                return 0xC405
            if a == 11:
                return 0
            return 0
        if region == 1:
            ln = self.lanes[(addr >> 10) & 3]
            pl = self._lane_pin_level(ln, pin_in)
            return ln.read_csr_with_pins(addr & 0xF, pl, pop_rx=True)
        if region == 2:
            return self.pkt_sram[addr & 0x1FF] & 0xFFFF
        if region == 3:
            return 0
        # 4..7: IMEM
        l_idx = region - 4
        if (self.lane_run >> l_idx) & 1:
            return 0
        return self.lanes[l_idx].imem[addr & 0x1FF] & 0xFFFF

    def _read_lane_csr(self, addr: int, pin_in: int) -> int:
        ln = self.lanes[(addr >> 10) & 3]
        pl = self._lane_pin_level(ln, pin_in)
        _v = ln.read_csr_with_pins(addr & 0xF, pl, pop_rx=False)
        return _v

    def _schedule_host_read(self, region: int, addr: int, pin_in: int) -> None:
        if region == 0:
            # Global registers are combinational: available on the
            # request edge, using pre-edge state.
            self.next_tx_word = self._host_read(region, addr, pin_in)

        elif region == 1:
            if 3600 <= self._step_n <= 3615:
                print("DBG_SCHED_CSR step", self._step_n, "addr", hex(addr & 0xFFF), "bit_cnt", self.bit_cnt, "word_idx", self.word_idx)
            self._pending_reads.append(["csr", region, addr & 0xFFF, 0, 0])
        elif region == 2:
            self._pending_reads.append(["sram", region, addr & 0xFFF, 0, 0])
        elif region == 3:
            self.next_tx_word = 0
        else:  # 4..7 IMEM: synchronous read; running check at capture
            self._pending_reads.append(["sram", region, addr & 0xFFF, 0, 0])

    def _inc_addr_read(self, region: int, addr: int) -> int:
        # Read-prefetch increment: match host_if inc_addr, which
        # holds CSR 12 and 13 (the prefetch skip in step() is
        # keyed only on 13; inc_addr itself holds both).
        if region == 0:
            return (addr & 0xFF0) | ((addr + 1) & 0xF)
        if region == 1:
            csr = addr & 0xF
            if csr in (12, 13):
                return addr
            return (addr & 0xFF0) | ((csr + 1) & 0xF)
        if region == 2 or region >= 4:
            return (addr & 0xE00) | ((addr + 1) & 0x1FF)
        return addr

    def _inc_addr(self, region: int, addr: int) -> int:
        if region == 0:
            return (addr & 0xFF0) | ((addr + 1) & 0xF)
        if region == 1:
            csr = addr & 0xF
            if csr in (12, 13):
                return addr
            return (addr & 0xFF0) | ((csr + 1) & 0xF)
        if region == 2 or region >= 4:
            return (addr & 0xE00) | ((addr + 1) & 0x1FF)
        return addr

    def _host_write(
        self,
        region: int,
        addr: int,
        data: int,
        pending: list[tuple],
        time_write: list[int],
        reset_lanes: list[int],
        trig_force: list[int],
        csr_writes: list[tuple] | None = None,
    ) -> None:
        global _DBG_P30_ACTIVE
        v = data & 0xFFFF
        if region == 0 and (addr & 0xF) == 1:
            self._reset_seen = True
        if region == 1 and (addr & 0xF) == 1 and v == 0x80:
            self._probe80_t = self.time_cnt
        if region == 0:
            a = addr & 0xF
            if a == 0:
                new_run = v & 0xF
                for i in range(4):
                    was = (self.lane_run >> i) & 1
                    now = (new_run >> i) & 1
                    _halted_before = self.lanes[i].halted_inst
                    if now:
                        self.lanes[i].halted_inst = 0
                        self.lanes[i].halt_pulse_pending = False
                    if now and not was:
                        # Do not arm prefetch/start_pending here: the
                        # lane loop drives HALT->PREFETCH->RUN from the
                        # pre-edge run_en, one posedge at a time, so the
                        # first instruction executes in ST_RUN two
                        # transitions after run_en rises.
                        self.lanes[i].restart_suppress = bool(_halted_before)
                        self.lanes[i].halt_stopped = False
                        if _halted_before:
                            self.lanes[i].restart_suppress_until = self.time_cnt + 100
                        self.lanes[i].stalling = False
                        self.lanes[i].pkt_wait_read = False
                self.lane_run = new_run
            elif a == 1:
                reset_lanes[0] |= v & 0xF
                for i in range(4):
                    if (v >> i) & 1:
                        self.lane_run &= ~(1 << i)
                        self.lanes[i].halted_inst = 0
                        # Soft reset (LANE_RESET / lane_soft_rst): clear
                        # sp and stack0..3, as lane_core.v does on
                        # !rst_n || soft_rst.  The pending reset consumed
                        # on the next edge also clears the whole lane
                        # (including sp/stack), so this immediate clear
                        # cannot be lost; a plain LANE_RUN 0->1 restart
                        # (a == 0 above) deliberately does not touch
                        # sp/stack.
                        self.lanes[i].sp = 0
                        self.lanes[i].stack = [0, 0, 0, 0]
            elif a == 2:
                self.pipe_cfg = v
            elif a == 3:
                self.irq_mask = v & 0xFF
                self.irq_sticky &= ~((v >> 8) & 0xF)
            elif 4 <= a <= 7:
                l_idx = a - 4
                if not ((self.lane_run >> l_idx) & 1):
                    self.lanes[l_idx].pc = v & 0x1FF
            elif a == 8:
                self._time_write_seen = True
                time_write.append(v)
            elif a == 11:
                trig_force[0] |= v & 0xF
        elif region == 1:
            l_idx = (addr >> 10) & 3
            csr = addr & 0xF
            # Region-1 CSR writes land on the completing edge (see
            # step(): applied at the end of this step, after the lane
            # loop has sampled pre-edge state), so keep them separate
            # from the one-step-delayed imem/pkt pending queue.
            if csr_writes is not None:
                csr_writes.append(("csr", l_idx, csr, v))
            else:
                pending.append(("csr", l_idx, csr, v))
        elif region == 2:
            pending.append(("pkt", addr & 0x1FF, v))
        elif region >= 4:
            l_idx = region - 4
            if not ((self.lane_run >> l_idx) & 1):
                pending.append(("imem", l_idx, addr & 0x1FF, v))

    def _step_phy_legacy(self, ln: _Lane, pin_level: int, rise: int, fall: int) -> None:  # unused
        if False:  # debug timeline removed
            self._dbg_last_pl = pin_level
            self._dbg_tl.append((self.time_cnt, "pl", pin_level))



        eff_period = (ln.dpll_cfg >> 4) & 0xFFF
        if eff_period == 0:
            eff_period = 1
        base_limit = eff_period - 1
        frac = ln.dpll_cfg & 0xF
        line_mode = ln.phy_cfg & 7
        if line_mode >= 6:
            line_mode = 0
        pin_drive = (ln.phy_cfg >> 3) & 3
        sync_mode = (ln.phy_cfg >> 5) & 3
        lsb_first = (ln.phy_cfg >> 7) & 1
        cpol = (ln.phy_cfg >> 8) & 1
        cpha = (ln.phy_cfg >> 9) & 1
        duplex = (ln.phy_cfg >> 10) & 1
        auto_crc_tx = (ln.phy_cfg >> 11) & 1
        auto_crc_rx = (ln.phy_cfg >> 12) & 1
        diff_rx = (ln.phy_cfg >> 13) & 1
        rx_on_p0 = (ln.phy_cfg >> 14) & 1
        stuff_len = ln.stuff_cfg & 7
        stuff_mode = (ln.stuff_cfg >> 3) & 1
        word_bits = (ln.stuff_cfg >> 4) & 0xF
        match_en = (ln.stuff_cfg >> 14) & 1
        n_phases = 3 if line_mode == 5 else 2
        se0_active = bool(diff_rx and ln.rx_en and (pin_level & 3) == 0)

        rx_in = (pin_level & 1) if (diff_rx or rx_on_p0) else ((pin_level >> 2) & 1)
        if duplex and (pin_drive == 3 or sync_mode == 3):
            rx_in = (pin_level >> 2) & 1

        def tx_load_word(prepare: bool = True, reset_cnt: bool = False) -> bool:
            if not ln.tx_en or ln.tx_active or ln.tx_fifo.empty:
                return False
            ln.tx_sr = ln.tx_fifo.pop()
            ln.tx_bits_rem = word_bits + 1
            ln.tx_active = True
            ln.tx_phase = 0
            if reset_cnt:
                ln.tx_cnt = 0
                ln.tx_frac = 0
                ln.tx_limit = base_limit
            ln.tx_line_state = ln.pin_out_val & 1
            if prepare:
                tx_prepare_bit()
            return True

        def tx_prepare_bit() -> None:
            if ln.tx_stuff_pend:
                e = (ln.tx_last_bit ^ 1) if stuff_mode == 1 else 0
                ln.tx_stuff_pend = False
                ln.tx_run_cnt = 0
                ln.tx_last_was_data = False
            else:
                if lsb_first:
                    b = ln.tx_sr & 1
                    ln.tx_sr = ln.tx_sr >> 1
                else:
                    b = (ln.tx_sr >> word_bits) & 1
                    ln.tx_sr = (ln.tx_sr << 1) & 0xFFFF
                ln.tx_bits_rem -= 1
                e = b
                ln.tx_last_was_data = True
                ln.tx_last_data_bit = b
                if stuff_len != 0:
                    if stuff_mode == 0:
                        if b == 1:
                            if ln.tx_run_cnt + 1 >= stuff_len:
                                ln.tx_stuff_pend = True
                                ln.tx_run_cnt = 0
                            else:
                                ln.tx_run_cnt += 1
                        else:
                            ln.tx_run_cnt = 0
                    else:
                        if ln.tx_run_cnt != 0 and b == ln.tx_last_bit:
                            if ln.tx_run_cnt + 1 >= stuff_len:
                                ln.tx_stuff_pend = True
                                ln.tx_run_cnt = 0
                            else:
                                ln.tx_run_cnt += 1
                        else:
                            ln.tx_last_bit = b
                            ln.tx_run_cnt = 1
                else:
                    ln.tx_run_cnt = 0
            ln.tx_cur_bit = e
            if line_mode == 0:
                s = e if (pin_drive == 3 or sync_mode == 3) else (e ^ cpol)
                ln.tx_sym0 = s
                ln.tx_sym1 = s
                ln.tx_sym2 = s
            elif line_mode == 1:
                if e == 0:
                    ln.tx_line_state ^= 1
                ln.tx_sym0 = ln.tx_line_state
                ln.tx_sym1 = ln.tx_line_state
            elif line_mode == 2:
                if e == 1:
                    ln.tx_line_state ^= 1
                ln.tx_sym0 = ln.tx_line_state
                ln.tx_sym1 = ln.tx_line_state
            elif line_mode == 3:
                ln.tx_sym0 = (e ^ 1) ^ cpol
                ln.tx_sym1 = e ^ cpol
            elif line_mode == 4:
                s0 = ln.tx_line_state ^ 1
                s1 = ln.tx_line_state if e == 0 else s0
                ln.tx_sym0 = s0
                ln.tx_sym1 = s1
                ln.tx_line_state = s1
            elif line_mode == 5:
                ln.tx_sym0 = 1 ^ cpol
                ln.tx_sym1 = e ^ cpol
                ln.tx_sym2 = 0 ^ cpol

        def tx_advance_bit() -> None:
            if auto_crc_tx and ln.tx_last_was_data:
                ln.tx_crc_step_en = True
                ln.tx_crc_step_bit = ln.tx_last_data_bit
            if ln.tx_bits_rem <= 0:
                ln.tx_active = False
                if ln.tx_en and not ln.tx_fifo.empty:
                    tx_load_word(prepare=False)
            else:
                tx_prepare_bit()

        def rx_emit_bit(e: int) -> None:
            if se0_active:
                ln.se0_det = 1
                return
            if match_en:
                if lsb_first:
                    mw = ((e & 1) << 7) | (ln.match_win >> 1)
                else:
                    mw = ((ln.match_win << 1) | (e & 1)) & 0xFF
                mm = (ln.match_cfg >> 8) & 0xFF
                mv = ln.match_cfg & 0xFF
                ln.match_win = mw
                if (mw & mm) == (mv & mm):
                    ln.sync_hit = 1
                    ln.stuff_cfg &= ~(1 << 14)
                    ln.rx_bit_cnt = 0
                    ln.rx_run_cnt = 0
                return
            if ln.rx_skip_stuff:
                exp = (ln.rx_last_bit ^ 1) if stuff_mode == 1 else 0
                if e != exp:
                    ln.stuff_err = 1
                ln.rx_skip_stuff = False
                ln.rx_run_cnt = 0
                return
            if auto_crc_rx:
                ln.rx_crc_step_en = True
                ln.rx_crc_step_bit = e & 1
            if stuff_len != 0:
                if stuff_mode == 0:
                    if e == 1:
                        if ln.rx_run_cnt + 1 >= stuff_len:
                            ln.rx_skip_stuff = True
                            ln.rx_run_cnt = 0
                        else:
                            ln.rx_run_cnt += 1
                    else:
                        ln.rx_run_cnt = 0
                else:
                    if ln.rx_run_cnt != 0 and e == ln.rx_last_bit:
                        if ln.rx_run_cnt + 1 >= stuff_len:
                            ln.rx_skip_stuff = True
                            ln.rx_run_cnt = 0
                        else:
                            ln.rx_run_cnt += 1
                    else:
                        ln.rx_last_bit = e
                        ln.rx_run_cnt = 1
            if lsb_first:
                sr_next = ((e & 1) << 15) | (ln.rx_sr >> 1)
            else:
                sr_next = ((ln.rx_sr << 1) | (e & 1)) & 0xFFFF
            ln.rx_sr = sr_next
            if ln.rx_bit_cnt == word_bits:
                if lsb_first:
                    word = sr_next >> (15 - word_bits)
                else:
                    word = sr_next & ((1 << (word_bits + 1)) - 1)
                ln.rx_push_en = True
                ln.rx_push_data = word & 0xFFFF
                ln.rx_sr = 0
                ln.rx_bit_cnt = 0
            else:
                ln.rx_bit_cnt = (ln.rx_bit_cnt + 1) & 0xF

        def rx_decode_sample(sample: int) -> None:
            if se0_active:
                # SE0 freezes the RX engine: do not decode, shift,
                # match, or update rx_prev_sym (NRZI reference).
                return
            if line_mode == 0 or line_mode == 3:
                e = sample if (pin_drive == 3 or sync_mode == 3) else (sample ^ cpol)
                rx_emit_bit(e)
            elif line_mode == 1:
                e = 1 if sample == ln.rx_prev_sym else 0
                ln.rx_prev_sym = sample
                rx_emit_bit(e)
            elif line_mode == 2:
                e = 1 if sample != ln.rx_prev_sym else 0
                ln.rx_prev_sym = sample
                rx_emit_bit(e)
            elif line_mode == 5:
                rx_emit_bit(sample ^ cpol)

        # SE0: sticky flag set immediately. The RX engine is frozen
        # for this cycle (see the se0_active returns below); the TX
        # engine still runs.
        if se0_active:
            ln.se0_det = 1

        if sync_mode == 3:
            # External clock on P1
            leading = ((fall >> 1) & 1) if cpol else ((rise >> 1) & 1)
            trailing = ((rise >> 1) & 1) if cpol else ((fall >> 1) & 1)
            if ln.tx_en and not ln.tx_active:
                tx_load_word(prepare=(cpha == 0), reset_cnt=True)
            if cpha == 0:
                if ln.rx_en and leading and not se0_active:
                    rx_emit_bit(rx_in)
                if ln.tx_en and ln.tx_active and trailing:
                    tx_advance_bit()
            else:
                if ln.tx_en and ln.tx_active and leading:
                    if ln.tx_bits_rem == word_bits + 1:
                        tx_prepare_bit()
                    else:
                        tx_advance_bit()
                if ln.rx_en and trailing and not se0_active:
                    rx_emit_bit(rx_in)
            ln.rx_prev = rx_in
            return

        # TX DPLL
        if ln.tx_en:
            if not ln.tx_active:
                tx_load_word(reset_cnt=True)
            else:
                tx_end = ln.tx_cnt >= ln.tx_limit
                if tx_end:
                    total = ln.tx_frac + frac
                    ln.tx_frac = total & 0xF
                    ln.tx_limit = base_limit + (total >> 4)
                    ln.tx_cnt = 0
                    if duplex and pin_drive == 3 and ln.rx_en and ln.tx_phase == 0 and not se0_active:
                        rx_decode_sample((pin_level >> 2) & 1)
                    ln.tx_phase += 1
                    if ln.tx_phase >= n_phases:
                        ln.tx_phase = 0
                        tx_advance_bit()
                else:
                    ln.tx_cnt += 1

        if se0_active:
            # Freeze the entire RX engine for this cycle (spec 6.4):
            # no RX sampling, no rx_cnt/rx_phase/rx_limit/rx_frac
            # advance, no dpll_locked/rx_h0/rx_prev_sym/match_win/
            # rx_sr update.  rx_prev still tracks the line, and the
            # TX engine above ran normally.
            ln.rx_prev = rx_in
            return

        # RX DPLL
        if not ln.rx_en:
            ln.dpll_locked = False
            ln.rx_cnt = 0
            ln.rx_frac = 0
            ln.rx_limit = base_limit
            ln.rx_phase = 0
            ln.rx_last_bit = 0
            ln.rx_run_cnt = 0
            ln.rx_skip_stuff = False
            ln.rx_prev = rx_in
            return

        if duplex and pin_drive == 3:
            ln.rx_prev = rx_in
            return

        edge = rx_in != ln.rx_prev
        snapped = False
        suppress_mid = False
        if sync_mode == 1 and edge:
            ln.rx_phase = 0
            ln.rx_limit = base_limit
            ln.rx_frac = 0
            ln.rx_cnt = 1 if base_limit > 0 else 0
            snapped = True
        elif sync_mode == 2:
            if not ln.dpll_locked and edge:
                ln.rx_phase = 1
                ln.rx_limit = base_limit
                ln.rx_frac = 0
                ln.rx_cnt = 1 if base_limit > 0 else 0
                ln.dpll_locked = True
                suppress_mid = True
                snapped = True
            elif ln.dpll_locked and edge:
                half = ln.rx_limit >> 1
                if (ln.rx_phase == 0 and ln.rx_cnt > half) or (ln.rx_phase == 1 and ln.rx_cnt <= half):
                    ln.rx_phase = 1
                    ln.rx_limit = base_limit
                    ln.rx_frac = 0
                    ln.rx_cnt = 1 if base_limit > 0 else 0
                    suppress_mid = True
                    snapped = True

        rx_end = (ln.rx_cnt >= ln.rx_limit) and not snapped
        rx_mid = (ln.rx_cnt == (ln.rx_limit >> 1)) and not suppress_mid

        if sync_mode == 2:
            # Manchester mid-bit window-locked CDR: always perform
            # Manchester (h0, h1) decoding on mid_tick regardless of LINE_MODE.
            if rx_mid:
                if ln.rx_phase == 0:
                    ln.rx_h0 = rx_in
                elif ln.rx_phase == 1:
                    h0, h1 = ln.rx_h0, rx_in
                    if h0 == h1:
                        ln.code_err = 1
                    rx_emit_bit(h1 ^ cpol)
        elif line_mode == 4:
            if rx_end:
                if ln.rx_phase == 0:
                    ln.rx_h0 = rx_in
                elif ln.rx_phase == 1:
                    rx_emit_bit(1 if ln.rx_h0 == rx_in else 0)
        elif line_mode == 5:
            if rx_end and ln.rx_phase == 1:
                rx_decode_sample(rx_in)
        else:
            if rx_end and ln.rx_phase == 0:
                rx_decode_sample(rx_in)

        if not snapped:
            if rx_end:
                total = ln.rx_frac + frac
                ln.rx_frac = total & 0xF
                ln.rx_limit = base_limit + (total >> 4)
                ln.rx_cnt = 0
                ln.rx_phase += 1
                if ln.rx_phase >= n_phases:
                    ln.rx_phase = 0
            else:
                ln.rx_cnt += 1
        ln.rx_prev = rx_in

    def _step_phy(self, ln: _Lane, snap: dict, pin_level: int, rise: int, fall: int,
                  manual_crc_step, phy_rst: bool, rx_flush_pulse: bool) -> bool:
        """RTL-faithful lane_phy edge update.

        All CSR / FIFO / idle decisions use the pre-edge ``snap``;
        PHY-internal state decisions use pre-edge values captured
        locally, so multiple nonblocking assignments in one RTL
        always block resolve as last-assignment-wins on the same
        registers.  Returns True if a sync-match cleared MATCH_EN.
        tx_pop_en / rx_push_en / CRC step enables set here commit
        on the *following* edge (handled by Model.step).
        """
        dpll_cfg = snap["dpll_cfg"]
        phy_cfg = snap["phy_cfg"]
        stuff_cfg = snap["stuff_cfg"]
        match_cfg = snap["match_cfg"]
        eff_period = (dpll_cfg >> 4) & 0xFFF
        if eff_period == 0:
            eff_period = 1
        base_limit = eff_period - 1
        frac = dpll_cfg & 0xF
        raw_line_mode = phy_cfg & 7
        line_mode = raw_line_mode if raw_line_mode < 6 else 6  # 6/7 = default
        pin_drive = (phy_cfg >> 3) & 3
        sync_mode = (phy_cfg >> 5) & 3
        lsb_first = (phy_cfg >> 7) & 1
        cpol = (phy_cfg >> 8) & 1
        cpha = (phy_cfg >> 9) & 1
        duplex = (phy_cfg >> 10) & 1
        auto_crc_tx = (phy_cfg >> 11) & 1
        auto_crc_rx = (phy_cfg >> 12) & 1
        diff_rx = (phy_cfg >> 13) & 1
        rx_on_p0 = (phy_cfg >> 14) & 1
        stuff_len = stuff_cfg & 7
        stuff_mode = (stuff_cfg >> 3) & 1
        word_bits = (stuff_cfg >> 4) & 0xF
        match_en = (stuff_cfg >> 14) & 1
        tx_en = snap["tx_en"]
        rx_en = snap["rx_en"]
        idle_p0 = snap["pin_out_val"] & 1
        tx_empty = snap["tx_empty"]
        tx_head = snap["tx_head"]
        se0_active = bool(diff_rx and rx_en and (pin_level & 3) == 0)

        # Pre-edge PHY state (locals; ln fields are written below)
        tx_cnt = snap["tx_cnt"]; tx_limit = snap["tx_limit"]; tx_frac = snap["tx_frac"]
        tx_phase = snap["tx_phase"]; tx_active = snap["tx_active"]
        tx_draining = snap["tx_draining"]; tx_first_bit = snap["tx_first_bit"]
        tx_shift = snap["tx_shift"]; tx_bit_cnt = snap["tx_bit_cnt"]
        tx_run_cnt = snap["tx_run_cnt"]; tx_last_bit = snap["tx_last_bit"]
        tx_stuff_pend = snap["tx_stuff_pend"]; tx_nrzi_state = snap["tx_nrzi_state"]
        rx_cnt = snap["rx_cnt"]; rx_limit = snap["rx_limit"]; rx_frac = snap["rx_frac"]
        rx_phase = snap["rx_phase"]; rx_shift = snap["rx_shift"]; rx_bit_cnt = snap["rx_bit_cnt"]
        rx_h0 = snap["rx_h0"]; rx_locked = snap["rx_locked"]
        rx_nrzi_prev = snap["rx_nrzi_prev"]; rx_run_cnt = snap["rx_run_cnt"]
        rx_last_bit = snap["rx_last_bit"]; rx_skip_stuff = snap["rx_skip_stuff"]
        match_win = snap["match_win"]; match_fill = snap.get("match_fill", 0)

        rx_in = (pin_level & 1) if (diff_rx or rx_on_p0) else ((pin_level >> 2) & 1)
        if duplex and (pin_drive == 3 or sync_mode == 3):
            rx_in = (pin_level >> 2) & 1
        # RX edge on the selected pin (pin_rise/pin_fall in RTL);
        # follow rx_in when duplex forces the RX source to P2.
        rx_pin = 2 if (duplex and (pin_drive == 3 or sync_mode == 3) and not diff_rx) else (0 if (diff_rx or rx_on_p0) else 2)
        # Loopback-fed RX pins go through loopback_val (registered
        # 1 cycle after the driving output), one cycle sooner than
        # the 2-stage external synchronizer; end-of-half-bit
        # sampling then lands on the following half-bit for them.
        _rx_phys = (snap.get("pin_map", 0) >> (rx_pin * 4)) & 0xF
        _lb_rx = bool(_rx_phys < 8 and ((snap.get("lb_en", 0) >> _rx_phys) & 1))
        rx_edge = bool(((rise >> rx_pin) & 1) or ((fall >> rx_pin) & 1))
        ext_sample_edge = bool(((fall >> 1) & 1) if (cpol ^ cpha) else ((rise >> 1) & 1))
        ext_shift_edge = bool(((rise >> 1) & 1) if (cpol ^ cpha) else ((fall >> 1) & 1))

        def first_bit(word: int) -> int:
            return (word & 1) if lsb_first else ((word >> word_bits) & 1)

        def curr_bit() -> int:
            return (tx_shift & 1) if lsb_first else ((tx_shift >> word_bits) & 1)

        def shift_tx(v: int) -> int:
            return (v >> 1) & 0xFFFF if lsb_first else ((v << 1) & 0xFFFF)

        def stuff_update(bit: int, run: int, last: int):
            """Symmetric stuffing update; returns (pend, run, last)."""
            if stuff_mode == 0:
                if bit == 1:
                    if run + 1 >= stuff_len:
                        return True, 0, last
                    return False, run + 1, last
                return False, 0, last
            if run != 0 and bit == last:
                if run + 1 >= stuff_len:
                    return True, 0, last
                return False, run + 1, last
            return False, 1, bit

        match_cleared = False

        # 1-cycle pulses cleared at the top of the RTL always block
        ln.tx_pop_en = False
        ln.rx_push_en = False
        ln.rx_push_data = 0
        ln.tx_crc_step_en = False
        ln.tx_crc_step_bit = 0
        ln.rx_crc_step_en = False
        ln.rx_crc_step_bit = 0

        if phy_rst:
            ln.tx_pending_load = False
            ln.tx_active = False; ln.tx_draining = False; ln.tx_first_bit = False
            ln.tx_sr = 0; ln.tx_bit_cnt = 0; ln.tx_cnt = 0; ln.tx_limit = base_limit
            ln.tx_frac = 0; ln.tx_phase = 0; ln.tx_nrzi_state = 0
            ln.tx_run_cnt = 0; ln.tx_stuff_pend = False
            ln.tx_out_val = 0; ln.tx_sclk_val = cpol
            ln.rx_sr = 0; ln.rx_bit_cnt = 0; ln.rx_cnt = 0; ln.rx_limit = base_limit
            ln.rx_frac = 0; ln.rx_phase = 0; ln.rx_h0 = 0; ln.rx_locked = False
            ln.rx_nrzi_prev = 0; ln.rx_last_bit = 0; ln.rx_run_cnt = 0
            ln.rx_skip_stuff = False; ln.match_win = 0; ln.match_fill = 0
            ln.rx_prev = rx_in
            return False

        tx_lead_transition = bool(duplex and pin_drive == 3 and sync_mode != 3
                                  and tx_active and tx_cnt >= tx_limit and tx_phase == 0)
        # ---------------- TX engine ----------------
        if not tx_en:
            ln.tx_pending_load = False
            ln.tx_active = False; ln.tx_draining = False; ln.tx_first_bit = False
            ln.tx_cnt = 0; ln.tx_limit = base_limit; ln.tx_frac = 0
            ln.tx_phase = 0; ln.tx_run_cnt = 0; ln.tx_stuff_pend = False
            ln.tx_sclk_val = cpol
        elif tx_draining:
            ln.tx_draining = False; ln.tx_active = False
        elif not tx_active:
            ln.tx_sclk_val = cpol
            if not tx_empty:
                ln.tx_pending_load = False
                fb = first_bit(tx_head)
                ln.tx_active = True; ln.tx_first_bit = True
                ln.tx_sclk_val = ((cpha ^ 1) & 1) if (pin_drive == 3 and cpha) else (cpol if pin_drive == 3 else cpol)
                # RTL: (pin_drive==3) ? (cpha ? ~cpol : cpol) : cpol
                ln.tx_sclk_val = ((~cpol) & 1) if (pin_drive == 3 and cpha) else cpol
                ln.tx_sr = tx_head; ln.tx_pop_en = True
                ln.tx_bit_cnt = word_bits + 1; ln.tx_cnt = 0; ln.tx_limit = base_limit
                ln.tx_frac = 0; ln.tx_phase = 0; ln.tx_nrzi_state = idle_p0
                ln.tx_stuff_pend = False; ln.tx_run_cnt = 0
                if line_mode == 0:
                    ln.tx_out_val = fb ^ (0 if (pin_drive == 3 or sync_mode == 3) else cpol)
                elif line_mode == 1:
                    nxt = idle_p0 if fb else (idle_p0 ^ 1)
                    ln.tx_nrzi_state = nxt; ln.tx_out_val = nxt
                elif line_mode == 2:
                    nxt = (idle_p0 ^ 1) if fb else idle_p0
                    ln.tx_nrzi_state = nxt; ln.tx_out_val = nxt
                elif line_mode == 3:
                    ln.tx_out_val = ((fb ^ 1) ^ cpol)
                elif line_mode == 4:
                    nxt = idle_p0 ^ 1
                    ln.tx_nrzi_state = nxt; ln.tx_out_val = nxt
                elif line_mode == 5:
                    ln.tx_out_val = 1 ^ cpol
                else:
                    ln.tx_out_val = fb ^ (0 if pin_drive == 3 else cpol)
        else:
            if sync_mode == 3:
                if ext_shift_edge:
                    cb = curr_bit()
                    if not tx_stuff_pend and auto_crc_tx and manual_crc_step is None:
                        ln.tx_crc_step_en = True; ln.tx_crc_step_bit = cb
                    if tx_stuff_pend:
                        ln.tx_stuff_pend = False; ln.tx_run_cnt = 0
                        ln.tx_out_val = cb
                    else:
                        if stuff_len and cb == (0 if stuff_mode else 1):
                            if tx_run_cnt + 1 >= stuff_len:
                                ln.tx_stuff_pend = True; ln.tx_run_cnt = 0
                            else:
                                ln.tx_run_cnt = tx_run_cnt + 1
                        else:
                            ln.tx_run_cnt = 0
                        if tx_bit_cnt == 1:
                            if not tx_empty:
                                ln.tx_sr = tx_head; ln.tx_pop_en = True
                                ln.tx_bit_cnt = word_bits + 1
                                ln.tx_out_val = first_bit(tx_head)
                            else:
                                ln.tx_active = False; ln.tx_bit_cnt = 0
                        else:
                            nxt_bit = ((tx_shift >> 1) & 1) if lsb_first else ((tx_shift >> (word_bits - 1)) & 1)
                            ln.tx_sr = shift_tx(tx_shift); ln.tx_bit_cnt = tx_bit_cnt - 1
                            ln.tx_out_val = nxt_bit
            else:
                # Drive at start of half-bit (tx_cnt == 0), except first-bit launch
                if tx_cnt == 0:
                    if tx_first_bit:
                        ln.tx_first_bit = False
                    else:
                        tb = ((tx_last_bit ^ 1) if stuff_mode else 0) if tx_stuff_pend else curr_bit()
                        if line_mode == 0:
                            ln.tx_out_val = tb ^ (0 if pin_drive == 3 else cpol)
                        elif line_mode == 1:
                            if tx_phase == 0:
                                nxt = tx_nrzi_state if tb else (tx_nrzi_state ^ 1)
                                ln.tx_nrzi_state = nxt; ln.tx_out_val = nxt
                        elif line_mode == 2:
                            if tx_phase == 0:
                                nxt = (tx_nrzi_state ^ 1) if tb else tx_nrzi_state
                                ln.tx_nrzi_state = nxt; ln.tx_out_val = nxt
                        elif line_mode == 3:
                            ln.tx_out_val = ((tb ^ 1) if tx_phase == 0 else tb) ^ cpol
                        elif line_mode == 4:
                            if tx_phase == 0:
                                nxt = tx_nrzi_state ^ 1
                                ln.tx_nrzi_state = nxt; ln.tx_out_val = nxt
                            else:
                                nxt = tx_nrzi_state if tb else (tx_nrzi_state ^ 1)
                                ln.tx_nrzi_state = nxt; ln.tx_out_val = nxt
                        elif line_mode == 5:
                            ln.tx_out_val = (1 ^ cpol) if tx_phase == 0 else ((tb ^ cpol) if tx_phase == 1 else (0 ^ cpol))
                        else:
                            ln.tx_out_val = tb ^ (0 if pin_drive == 3 else cpol)
                        if pin_drive == 3:
                            ln.tx_sclk_val = ((cpha ^ 1) & 1) if tx_phase == 0 else (cpol ^ 1 if not cpha else cpol)
                            # RTL: phase0 ? (cpha?~cpol:cpol) : (cpha?cpol:~cpol)
                            ln.tx_sclk_val = ((~cpol) & 1) if (tx_phase == 0 and cpha) else (cpol if (tx_phase == 0 or cpha) else ((~cpol) & 1))
                if tx_cnt >= tx_limit:
                    ln.tx_cnt = 0
                    tot = tx_frac + frac
                    ln.tx_frac = tot & 0xF
                    ln.tx_limit = base_limit + (1 if tot >= 16 else 0)
                    advance = False
                    if line_mode == 5:
                        if tx_phase == 2:
                            ln.tx_phase = 0; advance = True
                        else:
                            ln.tx_phase = tx_phase + 1
                    else:
                        if tx_phase == 1:
                            ln.tx_phase = 0; advance = True
                        else:
                            ln.tx_phase = 1
                    if advance:
                        if tx_stuff_pend:
                            ln.tx_stuff_pend = False; ln.tx_run_cnt = 0
                        else:
                            if auto_crc_tx and manual_crc_step is None:
                                ln.tx_crc_step_en = True; ln.tx_crc_step_bit = curr_bit()
                            if stuff_len:
                                pend, run, last = stuff_update(curr_bit(), tx_run_cnt, tx_last_bit)
                                ln.tx_stuff_pend = pend; ln.tx_run_cnt = run; ln.tx_last_bit = last
                            else:
                                ln.tx_run_cnt = 0
                            if tx_bit_cnt == 1:
                                if not tx_empty:
                                    ln.tx_sr = tx_head; ln.tx_pop_en = True
                                    ln.tx_bit_cnt = word_bits + 1
                                else:
                                    ln.tx_draining = True; ln.tx_bit_cnt = 0
                            else:
                                ln.tx_sr = shift_tx(tx_shift); ln.tx_bit_cnt = tx_bit_cnt - 1
                else:
                    ln.tx_cnt = tx_cnt + 1

        # ---------------- RX engine ----------------
        if se0_active:
            ln.se0_det = 1
        elif not rx_en:
            ln.rx_cnt = 0; ln.rx_limit = base_limit; ln.rx_frac = 0
            ln.rx_phase = 0; ln.rx_locked = False; ln.rx_last_bit = 0
            ln.rx_run_cnt = 0; ln.rx_skip_stuff = False
        else:
            rx_bit_valid = False; rx_decoded = 0
            if duplex and pin_drive == 3 and sync_mode != 3:
                # Duplex clocked controller: RX samples P2 on the
                # TX phase 0->1 transition, not on the RX DPLL.
                if tx_lead_transition:
                    rx_bit_valid = True
                    if line_mode == 1:
                        rx_decoded = 1 if rx_in == rx_nrzi_prev else 0
                        ln.rx_nrzi_prev = rx_in
                    elif line_mode == 2:
                        rx_decoded = 1 if rx_in != rx_nrzi_prev else 0
                        ln.rx_nrzi_prev = rx_in
                    elif line_mode == 5:
                        rx_decoded = rx_in ^ cpol
                    else:
                        rx_decoded = rx_in
            elif sync_mode == 3:
                if ext_sample_edge:
                    rx_bit_valid = True; rx_decoded = rx_in
            elif sync_mode == 2:
                if not rx_locked and rx_edge:
                    ln.rx_locked = True; ln.rx_phase = 1; ln.rx_limit = base_limit
                    ln.rx_frac = 0; ln.rx_cnt = 1 if base_limit > 0 else 0
                elif rx_locked and rx_edge and ((rx_phase == 0 and rx_cnt > (rx_limit >> 1)) or (rx_phase == 1 and rx_cnt <= (rx_limit >> 1))):
                    ln.rx_phase = 1; ln.rx_limit = base_limit; ln.rx_frac = 0
                    ln.rx_cnt = 1 if base_limit > 0 else 0
                else:
                    if rx_cnt == (rx_limit >> 1):
                        if rx_phase == 0:
                            ln.rx_h0 = rx_in
                        else:
                            if rx_h0 == rx_in:
                                ln.code_err = 1
                            rx_bit_valid = True; rx_decoded = rx_in ^ cpol
                    if rx_cnt >= rx_limit:
                        ln.rx_cnt = 0
                        tot = rx_frac + frac
                        ln.rx_frac = tot & 0xF; ln.rx_limit = base_limit + (1 if tot >= 16 else 0)
                        ln.rx_phase = rx_phase ^ 1
                    else:
                        ln.rx_cnt = rx_cnt + 1
            else:
                if sync_mode == 1 and rx_edge:
                    ln.rx_phase = 0; ln.rx_limit = base_limit; ln.rx_frac = 0
                    ln.rx_cnt = 1 if base_limit > 0 else 0
                elif rx_cnt >= rx_limit:
                    ln.rx_cnt = 0
                    tot = rx_frac + frac
                    ln.rx_frac = tot & 0xF; ln.rx_limit = base_limit + (1 if tot >= 16 else 0)
                    if line_mode == 5:
                        if rx_phase == 1:
                            rx_bit_valid = True; rx_decoded = rx_in ^ cpol
                        ln.rx_phase = 0 if rx_phase == 2 else rx_phase + 1
                    else:
                        _samp_phase = 1 if (frac == 0 and _lb_rx) else 0
                        if rx_phase == 0 and line_mode == 4:
                            ln.rx_h0 = rx_in
                        elif rx_phase == 1 and line_mode == 4:
                            rx_bit_valid = True
                            rx_decoded = 1 if rx_in == rx_h0 else 0
                        elif rx_phase == _samp_phase:
                            rx_bit_valid = True
                            if line_mode == 1:
                                rx_decoded = 1 if rx_in == rx_nrzi_prev else 0
                                ln.rx_nrzi_prev = rx_in
                            elif line_mode == 2:
                                rx_decoded = 1 if rx_in != rx_nrzi_prev else 0
                                ln.rx_nrzi_prev = rx_in
                            else:
                                rx_decoded = rx_in ^ (0 if pin_drive == 3 else cpol)
                        ln.rx_phase = rx_phase ^ 1
                else:
                    ln.rx_cnt = rx_cnt + 1
            if rx_bit_valid:
                if match_en:
                    mw = (((rx_decoded & 1) << 7) | (match_win >> 1)) if lsb_first else (((match_win << 1) | (rx_decoded & 1)) & 0xFF)
                    ln.match_win = mw
                    if (mw & ((match_cfg >> 8) & 0xFF)) == ((match_cfg & 0xFF) & ((match_cfg >> 8) & 0xFF)):
                        ln.sync_hit = 1; match_cleared = True
                        ln.rx_bit_cnt = 0; ln.rx_run_cnt = 0
                else:
                    skip_this = False
                    if rx_skip_stuff:
                        ln.rx_skip_stuff = False; skip_this = True
                        if rx_decoded != ((rx_last_bit ^ 1) if stuff_mode else 0):
                            ln.stuff_err = 1
                        ln.rx_run_cnt = 0
                    elif stuff_len:
                        if stuff_mode == 0:
                            if rx_decoded == 1:
                                if rx_run_cnt + 1 >= stuff_len:
                                    ln.rx_skip_stuff = True; ln.rx_run_cnt = 0
                                else:
                                    ln.rx_run_cnt = rx_run_cnt + 1
                            else:
                                ln.rx_run_cnt = 0
                        else:
                            if rx_run_cnt != 0 and rx_decoded == rx_last_bit:
                                if rx_run_cnt + 1 >= stuff_len:
                                    ln.rx_skip_stuff = True; ln.rx_run_cnt = 0
                                else:
                                    ln.rx_run_cnt = rx_run_cnt + 1
                            else:
                                ln.rx_last_bit = rx_decoded; ln.rx_run_cnt = 1
                    if not skip_this:
                        if auto_crc_rx and manual_crc_step is None:
                            ln.rx_crc_step_en = True; ln.rx_crc_step_bit = rx_decoded & 1
                        if rx_bit_cnt == word_bits:
                            ln.rx_push_en = not rx_flush_pulse
                            if lsb_first:
                                ln.rx_push_data = (((rx_decoded & 1) << 15) | (rx_shift >> 1)) >> (15 - word_bits)
                            else:
                                ln.rx_push_data = ((rx_shift << 1) | (rx_decoded & 1)) & 0xFFFF
                            ln.rx_sr = 0; ln.rx_bit_cnt = 0
                        else:
                            ln.rx_sr = (((rx_decoded & 1) << 15) | (rx_shift >> 1)) if lsb_first else ((rx_shift << 1) | (rx_decoded & 1)) & 0xFFFF
                            ln.rx_bit_cnt = rx_bit_cnt + 1
        ln.rx_prev = rx_in
        return match_cleared

    def step(self, given: dict[str, int]) -> dict[str, int | None]:
        self._step_n += 1
        ui_in = int(given["ui_in"]) & 0xFF
        uio_in = int(given["uio_in"]) & 0xFF
        # 1. Outputs visible before rising clock edge
        uo_out, uio_out, uio_oe = self._compute_outputs()
        # 2. Sample synchronized inputs from the start of the step:
        # ui_s2 / uio_s2 hold the values registered at the previous
        # edge (RTL sync2 pre-edge).  Both chains advance only at
        # the end of step(), below.
        pin_in = self._pin_in()
        pipe_cfg_pre = self.pipe_cfg
        # RTL nonblocking semantics: a read capture landing on this
        # same edge must not affect the tx_shift loader on this edge;
        # the loader uses next_tx_word as it was before this edge.
        _next_tx_word_pre = self.next_tx_word
        # Whether a TIME_NOW write had completed before this step
        # (lane-visible TIME lag compensation; see _lane_time).
        _time_write_seen_pre = self._time_write_seen

        # Registered host reads due on this edge.  This runs before
        # host SPI / lane execution so captures see pre-edge state
        # (the state presented during the interval just ended).
        host_rx_pop = [False] * 4
        if self._pending_reads:
            _remaining_reads: list[list] = []
            for _entry in self._pending_reads:
                _kind, _region, _addr, _stage, _data = _entry
                if _kind == "csr":
                    if 3600 <= self._step_n <= 3615:
                        print("DBG_CSR_CAPTURE step", self._step_n, "addr", hex(_addr), "pin_in", hex(pin_in), "next_pre", hex(self.next_tx_word), "crc_state", hex(self.lanes[(_addr >> 10) & 3].crc_state), "tx_crc_en", self.lanes[(_addr >> 10) & 3].tx_crc_step_en, self.lanes[(_addr >> 10) & 3].tx_crc_step_bit, "rx_crc_en", self.lanes[(_addr >> 10) & 3].rx_crc_step_en, self.lanes[(_addr >> 10) & 3].rx_crc_step_bit)
                    self.next_tx_word = self._read_lane_csr(_addr, pin_in)
                    if 3600 <= self._step_n <= 3615:
                        print("DBG_CSR_CAPTURED", hex(self.next_tx_word))
                    if (_addr & 0xF) == 13:
                        _li = (_addr >> 10) & 3
                        if self.lanes[_li].rx_fifo.cnt > 0:
                            # The head was peeked above on this capture
                            # edge; pop it once at the end of this same
                            # edge (section 8b), unless a lane/pipe pop
                            # already claimed the same head on this edge.
                            host_rx_pop[_li] = True
                elif _stage == 0:
                    # First following edge: the synchronous read port
                    # registers the array data now.  Snapshot the
                    # array contents; the IMEM running check is still
                    # evaluated at delivery (second following edge).
                    if _region >= 4:
                        _snap = self.lanes[_region - 4].imem[_addr & 0x1FF] & 0xFFFF
                    else:
                        _snap = self.pkt_sram[_addr & 0x1FF] & 0xFFFF
                    _remaining_reads.append([_kind, _region, _addr, 1, _snap])
                else:
                    # Second following edge: deliver the data registered
                    # by the synchronous read port on the first edge.
                    # The IMEM running check is evaluated at this
                    # capture edge, matching the p9 HALT-at-request case.
                    if _region >= 4 and ((self.lane_run >> (_region - 4)) & 1) and not self.lanes[_region - 4].halt_pulse_pending:
                        self.next_tx_word = 0
                    else:
                        self.next_tx_word = _data & 0xFFFF
            self._pending_reads = _remaining_reads
        cs_n_s = self.ui_s2 & 1
        sck_s = (self.ui_s2 >> 1) & 1
        mosi_s = (self.ui_s2 >> 2) & 1

        cs_fall = (cs_n_s == 0) and (self.cs_n_prev == 1)
        sck_rise = (cs_n_s == 0) and (sck_s == 1) and (self.sck_prev == 0)
        sck_fall = (cs_n_s == 0) and (sck_s == 0) and (self.sck_prev == 1)
        loader_occurred = False
        # Track updates for this rising edge
        rd_pending_at_start = self.pkt_rd_pending
        run_at_start = self.lane_run
        run_write = False
        run_write_mask = 0
        reset_lanes = [0]  # lanes reset by LANE_RESET on this edge
        trig_force = [0]  # TRIG_FORCE mask applying on this edge
        new_pending: list[tuple] = []  # host writes queued for the next edge
        host_csr_now: list[tuple] = []  # region-1 CSR writes completing this edge
        lane_csr_writes: dict[tuple[int, int], int] = {}
        time_write: list[int] = []
        send_reqs: list[tuple[int, int, int]] = []  # (lane, tgt, val)
        pkt_reqs: list[tuple[int, int, int, int, int]] = []  # (lane, is_wr, addr, rd, auto_inc)
        trig_sets: list[int] = []
        # Lane FIFO accesses on this edge (lane push/pop priority over host)
        lane_tx_push = [False] * 4
        lane_rx_pop = [False] * 4
        lane_rx_push = [False] * 4

        def _do_sck_fall() -> None:
            if 3600 <= self._step_n <= 3615:
                print("DBG_FALL step", self._step_n, "bit_cnt", self.bit_cnt, "word_idx", self.word_idx, "tx_shift", hex(self.tx_shift), "next", hex(self.next_tx_word), "next_pre", hex(_next_tx_word_pre), "cmd_wr", self.cmd_is_write)
            if self.bit_cnt == 0:
                load_w = _next_tx_word_pre if (self.word_idx == 2 and self.cmd_is_write == 0) else 0
                self.tx_shift = load_w & 0xFFFF
                self.miso = (load_w >> 15) & 1
            else:
                self.miso = (self.tx_shift >> 14) & 1
                self.tx_shift = (self.tx_shift << 1) & 0xFFFF

        # 3. Host SPI interface
        if cs_n_s == 1:
            self.bit_cnt = 0
            self.word_idx = 0
            self.miso = 0
        else:
            if cs_fall:
                h_bits = 0
                for i in range(4):
                    if self.lanes[i].halted_inst:
                        h_bits |= 1 << i
                status = (h_bits << 4) | (self.lane_run & 0xF)
                self.tx_shift = (0xC1 << 8) | status
                self.miso = 1
            if sck_rise:
                self._fall_seen_rise = True
                rx_word = ((self.rx_shift << 1) | mosi_s) & 0xFFFF
                self.rx_shift = rx_word
                bc = self.bit_cnt
                self.bit_cnt = (bc + 1) & 0xF
                if bc == 7 and self.word_idx == 2 and self.cmd_is_write == 0:
                    if not (self.cmd_region == 1 and (self.cur_addr & 0xF) == 13):
                        self.cur_addr = self._inc_addr_read(self.cmd_region, self.cur_addr)
                        self._schedule_host_read(self.cmd_region, self.cur_addr, pin_in)
                elif bc == 15:
                    widx = self.word_idx
                    self.word_idx = 2 if widx == 2 else (widx + 1)
                    if widx == 0:
                        self.cmd_is_write = (rx_word >> 15) & 1
                        self.cmd_region = (rx_word >> 12) & 7
                        self.cur_addr = rx_word & 0xFFF
                        self._prefetch_done = False
                        self._prefetch_count = 0
                        self._read_initial_csr = (rx_word & 0xF) if self.cmd_region == 1 else None
                        if self.cmd_is_write == 0:
                            self._schedule_host_read(self.cmd_region, self.cur_addr, pin_in)
                    elif widx >= 1 and self.cmd_is_write == 1:
                        if self.cmd_region == 0 and (self.cur_addr & 0xF) == 0:
                            run_write = True
                            run_write_mask = rx_word & 0xF
                        self._host_write(
                            self.cmd_region, self.cur_addr, rx_word,
                            new_pending, time_write, reset_lanes, trig_force,
                            host_csr_now,
                        )
                        self.cur_addr = self._inc_addr(self.cmd_region, self.cur_addr)
            if sck_fall:
                _do_sck_fall()

        # Host region-1 CSR writes completing on this edge are
        # registered now and sampled by the lane on the following
        # rising edge (spec 3.4).  Queue them for the next step;
        # the queue sampled this step is self._deferred_csr, taken
        # below into a local before it is replaced.  Reset priority
        # is decided at this write edge, not at the sampling edge:
        # host_csr_wr is registered on this completing edge and is
        # present only during the next interval, so it is consumed on
        # the following posedge.  It collides with a soft reset only
        # if lane_soft_rst is also registered on this same edge
        # (reset_lanes completing now); a reset_pending pulse from a
        # reset registered on the previous edge is consumed on this
        # edge, before the host write pulse exists, so it must not
        # drop the write.
        _deferred_now = self._deferred_csr
        for _e in host_csr_now:
            if len(_e) >= 4 and _e[2] == 11 and _e[3] == 0x4774:
                print("DBG_HOSTCSR_WR step", self._step_n, _e, "deferred_now", _deferred_now)
        self._deferred_csr = [
            (_l, _c, _v, bool((reset_lanes[0] >> _l) & 1))
            for (_k, _l, _c, _v) in host_csr_now if _k == "csr"
        ]

        # 4. Pre-edge PHY snapshots, then lane core execution.
        # The PHY engine runs after core+router below, but every
        # decision uses these snapshots, so core/router observe
        # pre-edge PHY/FIFO state (RTL nonblocking semantics).
        prev_rx_push_en = [ln.rx_push_en for ln in self.lanes]
        prev_rx_push_data = [ln.rx_push_data for ln in self.lanes]
        prev_tx_pop_en = [ln.tx_pop_en for ln in self.lanes]
        prev_tx_crc_en = [ln.tx_crc_step_en for ln in self.lanes]
        prev_tx_crc_bit = [ln.tx_crc_step_bit for ln in self.lanes]
        prev_rx_crc_en = [ln.rx_crc_step_en for ln in self.lanes]
        prev_rx_crc_bit = [ln.rx_crc_step_bit for ln in self.lanes]
        reset_pending_pre = [ln.reset_pending for ln in self.lanes]
        rx_was_full = [ln.rx_fifo.full for ln in self.lanes]
        se0_pre = [False] * 4
        manual_crc_step: list[int | None] = [None] * 4
        late_set: list[bool] = [False] * 4
        phy_snaps = []
        for _ln in self.lanes:
            phy_snaps.append({
                "dpll_cfg": _ln.dpll_cfg, "phy_cfg": _ln.phy_cfg,
                "stuff_cfg": _ln.stuff_cfg, "match_cfg": _ln.match_cfg,
                "crc_poly": _ln.crc_poly, "crc_state": _ln.crc_state,
                "tx_en": _ln.tx_en, "rx_en": _ln.rx_en,
                "pin_out_val": _ln.pin_out_val,
                "tx_active": _ln.tx_active, "tx_draining": _ln.tx_draining,
                "tx_first_bit": _ln.tx_first_bit, "tx_shift": _ln.tx_sr,
                "tx_bit_cnt": _ln.tx_bit_cnt, "tx_cnt": _ln.tx_cnt,
                "tx_limit": _ln.tx_limit, "tx_frac": _ln.tx_frac,
                "tx_phase": _ln.tx_phase, "tx_nrzi_state": _ln.tx_nrzi_state,
                "tx_run_cnt": _ln.tx_run_cnt, "tx_last_bit": _ln.tx_last_bit,
                "tx_stuff_pend": _ln.tx_stuff_pend,
                "rx_shift": _ln.rx_sr, "rx_bit_cnt": _ln.rx_bit_cnt,
                "rx_cnt": _ln.rx_cnt, "rx_limit": _ln.rx_limit,
                "rx_frac": _ln.rx_frac, "rx_phase": _ln.rx_phase,
                "rx_h0": _ln.rx_h0, "rx_locked": _ln.rx_locked,
                "rx_nrzi_prev": _ln.rx_nrzi_prev,
                "rx_run_cnt": _ln.rx_run_cnt, "rx_last_bit": _ln.rx_last_bit,
                "rx_skip_stuff": _ln.rx_skip_stuff, "match_win": _ln.match_win,
                "match_fill": getattr(_ln, "match_fill", 0),
                "tx_empty": _ln.tx_fifo.empty, "tx_head": _ln.tx_fifo.peek(),
                "tx_cnt_fifo": _ln.tx_fifo.cnt, "rx_cnt_fifo": _ln.rx_fifo.cnt,
                "rx_head": _ln.rx_fifo.peek(),
                "pin_map": _ln.pin_map, "lb_en": (pipe_cfg_pre >> 8) & 0xFF,
            })
        pl_arr = [0] * 4; rise_arr = [0] * 4; fall_arr = [0] * 4
        tx_push_core_val: list = [None] * 4
        tx_push_ext_val: list = [None] * 4
        rx_push_core_val: list = [None] * 4
        rx_push_host_val: list = [None] * 4
        tx_push_host_val: list = [None] * 4
        pipe_rx_pop = [False] * 4
        # Halt pulses registered on the previous edge land in host_if
        # on this posedge, after the SPI case (so a cs_fall status
        # load and a completing LANE_RUN write see pre-pulse values)
        # and before lane execution.
        for _ln in self.lanes:
            if _ln.restart_deferred_halt and self.time_cnt >= _ln.restart_suppress_until:
                _ln.restart_deferred_halt = False
                _ln.halt_stopped = False
                _ln.halted_inst = 1
                _ln.state = 0
                self.lane_run &= ~(1 << self.lanes.index(_ln))
                self.irq_sticky |= 1 << self.lanes.index(_ln)
        for _ln in self.lanes:
            if _ln.halt_pulse_pending and not _ln.reset_pending:
                _ln.halt_pulse_pending = False
                if _ln.restart_suppress:
                    _ln.restart_suppress = False
                    _ln.restart_deferred_halt = True
                    _ln.halt_stopped = True
                else:
                    _ln.halted_inst = 1
                    self.lane_run &= ~(1 << self.lanes.index(_ln))
                    self.irq_sticky |= 1 << self.lanes.index(_ln)

        _lane_time = self.time_cnt & 0xFFFF
        _dl_time = _lane_time
        for i in range(4):
            ln = self.lanes[i]
            if ln.reset_pending:
                if 2275 <= self._step_n <= 3610:
                    print("DBG_RESET_PENDING step", self._step_n, "lane", i, "crc", hex(ln.crc_state), "poly", hex(ln.crc_poly))
                _crc_poly_keep = ln.crc_poly; _crc_state_keep = ln.crc_state
                # LANE_RESET soft_rst pulse applies on the edge after the
                # host write: the lane executed normally on the write
                # edge.  The reset itself clears all architectural
                # state unconditionally, including PIN_MAP, tx_en,
                # PHY_CFG and CRC poly/state (lane_core.v / lane_phy.v /
                # crc_engine.v reset branches), so no state is preserved.
                ln.reset_state()
                ln.crc_poly = _crc_poly_keep; ln.crc_state = _crc_state_keep
                # Soft reset clears the return stack (sp and stack0..3),
                # unlike a plain LANE_RUN restart.  reset_state() already
                # does this; make it explicit so a RET after a soft
                # reset cannot read stale entries.
                ln.sp = 0
                ln.stack = [0, 0, 0, 0]
                # A LANE_RESET write completing on this same edge
                # asserts a second soft_rst pulse in RTL; re-arm so
                # that pulse is not dropped by this consumption.
                if (reset_lanes[0] >> i) & 1:
                    ln.reset_pending = True
                continue
            ln.halt_capture_pending = False
            if (reset_lanes[0] >> i) & 1:
                # Queue the reset for the next edge; the lane still
                # executes on the write edge with pre-edge lane_run.
                ln.reset_pending = True
            pl = self._lane_pin_level(ln, pin_in)
            rise = pl & (~ln.pin_prev & 0xF)
            fall = (~pl & 0xF) & ln.pin_prev
            # Defer sticky/pin_prev update until after lane execution:
            # RTL CSR_R for CSR2 reads the pre-edge sticky registers,
            # while pin_rise/pin_fall are combinational from pin_prev.
            pl_arr[i] = pl; rise_arr[i] = rise; fall_arr[i] = fall
            se0_pre[i] = bool(((ln.phy_cfg >> 13) & 1) and ln.rx_en and (pl & 3) == 0)

            run_for_edge = run_at_start if (run_write or ((reset_lanes[0] >> i) & 1)) else self.lane_run
            if ln.halt_stopped:
                ln.rise_sticky |= rise; ln.fall_sticky |= fall; ln.pin_prev = pl
                continue
            if not ((run_for_edge >> i) & 1):
                ln.rise_sticky |= rise; ln.fall_sticky |= fall; ln.pin_prev = pl
                ln.state = 0
                continue

            if ln.state == 0:
                # ST_HALT -> ST_PREFETCH: ren is asserted for the
                # following cycle; no instruction executes yet.
                ln.rise_sticky |= rise; ln.fall_sticky |= fall; ln.pin_prev = pl
                ln.state = 1
                ln.prefetch = True
                ln.start_pending = False
                continue
            if ln.state == 1:
                # ST_PREFETCH -> ST_RUN: IMEM dout registers now;
                # the first instruction executes next cycle.
                ln.rise_sticky |= rise; ln.fall_sticky |= fall; ln.pin_prev = pl
                ln.inst_reg = ln.imem[ln.pc & 0x1FF] & 0xFFFF
                ln.state = 2
                ln.prefetch = False
                continue

            inst = ln.inst_reg
            op = (inst >> 12) & 0xF
            if not (op == 0xB and ((inst >> 10) & 3) == 1):
                ln.restart_suppress = False
            diff = (_dl_time - ln.dl) & 0xFFFF
            dl_reached = ((diff >> 15) & 1) == 0
            dl_past = dl_reached and (diff != 0)
            advance = True

            if op == 0x0:  # ALU
                rd = (inst >> 10) & 3
                rs = (inst >> 8) & 3
                fn = (inst >> 4) & 0xF
                imm4 = inst & 0xF
                a = ln.r[rd]
                b = ln.r[rs]
                if fn == 0:
                    res = b
                    ln.r[rd] = res
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 1:
                    s = a + b
                    res = s & 0xFFFF
                    ln.r[rd] = res
                    ln.flag_c = (s >> 16) & 1
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 2:
                    s = a + ((~b) & 0xFFFF) + 1
                    res = s & 0xFFFF
                    ln.r[rd] = res
                    ln.flag_c = (s >> 16) & 1
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 3:
                    res = a & b
                    ln.r[rd] = res
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 4:
                    res = a | b
                    ln.r[rd] = res
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 5:
                    res = a ^ b
                    ln.r[rd] = res
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 6:
                    res = (~b) & 0xFFFF
                    ln.r[rd] = res
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 7:
                    s = a + ((~b) & 0xFFFF) + 1
                    res = s & 0xFFFF
                    ln.flag_c = (s >> 16) & 1
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 8:
                    sh = (b & 0xF) if imm4 == 0 else imm4
                    if sh > 0:
                        ln.flag_c = (a >> (16 - sh)) & 1
                        res = (a << sh) & 0xFFFF
                        ln.r[rd] = res
                    else:
                        res = a
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 9:
                    sh = (b & 0xF) if imm4 == 0 else imm4
                    if sh > 0:
                        ln.flag_c = (a >> (sh - 1)) & 1
                        res = (a >> sh) & 0xFFFF
                        ln.r[rd] = res
                    else:
                        res = a
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 0xA:
                    s = a + imm4
                    res = s & 0xFFFF
                    ln.r[rd] = res
                    ln.flag_c = (s >> 16) & 1
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 0xB:
                    s = a + ((~imm4) & 0xFFFF) + 1
                    res = s & 0xFFFF
                    ln.r[rd] = res
                    ln.flag_c = (s >> 16) & 1
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 0xC:
                    res = a & imm4
                    ln.r[rd] = res
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 0xD:
                    res = a | imm4
                    ln.r[rd] = res
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1
                elif fn == 0xE:
                    manual_crc_step[i] = b & 1
                elif fn == 0xF:
                    if imm4 & 1:
                        res = int(format(b & 0xFFFF, '016b')[::-1], 2)
                    else:
                        res = (((b & 0xFF) << 8) | ((b >> 8) & 0xFF))
                    ln.r[rd] = res
                    ln.flag_z = 1 if res == 0 else 0
                    ln.flag_n = (res >> 15) & 1

            elif op == 0x1:  # LDI
                rd = (inst >> 10) & 3
                hi = (inst >> 8) & 3
                imm8 = inst & 0xFF
                if hi == 0:
                    res = imm8
                elif hi == 1:
                    res = (imm8 << 8) | (ln.r[rd] & 0xFF)
                elif hi == 2:
                    res = 0xFF00 | imm8
                else:
                    s = ln.r[rd] + imm8
                    ln.flag_c = (s >> 16) & 1
                    res = s & 0xFFFF
                ln.r[rd] = res
                ln.flag_z = 1 if res == 0 else 0
                ln.flag_n = (res >> 15) & 1

            elif op == 0x2:  # TIME / DL
                rd = (inst >> 10) & 3
                mode = (inst >> 8) & 3
                imm8 = inst & 0xFF
                if mode == 0:
                    ln.r[rd] = _lane_time & 0xFFFF
                elif mode == 1:
                    ln.dl = ln.r[rd] if imm8 == 0 else ((_lane_time + imm8) & 0xFFFF)
                elif mode == 2:
                    ln.dl = (ln.dl + (ln.r[rd] if imm8 == 0 else imm8)) & 0xFFFF
                else:
                    if rd == 0:  # WAITDL
                        if not ln.stalling and dl_past:
                            ln.flag_late = 1; late_set[i] = True
                        if not dl_reached:
                            ln.stalling = True
                            advance = False
                        else:
                            ln.stalling = False
                    elif rd == 1:
                        ln.dl = _lane_time & 0xFFFF
                    elif rd == 2:
                        res = (_lane_time - ln.dl) & 0xFFFF
                        ln.r[0] = res
                        ln.flag_z = 1 if res == 0 else 0
                        ln.flag_n = (res >> 15) & 1
                    elif rd == 3:
                        res = ln.stamp & 0xFFFF
                        ln.r[0] = res
                        ln.flag_z = 1 if res == 0 else 0
                        ln.flag_n = (res >> 15) & 1

            elif op == 0x3:  # PIN / PIN.AT
                at_dl = (inst >> 11) & 1
                is_oe = (inst >> 10) & 1
                pmode = (inst >> 8) & 3
                msk = (inst >> 4) & 0xF
                val = inst & 0xF
                if at_dl:
                    if not ln.stalling and dl_past:
                        ln.flag_late = 1; late_set[i] = True
                    if not dl_reached:
                        ln.stalling = True
                        advance = False
                    else:
                        ln.stalling = False
                if advance:
                    if pmode == 0:
                        if is_oe == 0:
                            ln.pin_out_oe |= msk
                            ln.pin_out_val = (ln.pin_out_val & ~msk) | (val & msk)
                        else:
                            for j in range(4):
                                if (msk >> j) & 1:
                                    if (val >> j) & 1:
                                        ln.pin_out_oe &= ~(1 << j)
                                    else:
                                        ln.pin_out_oe |= 1 << j
                                        ln.pin_out_val &= ~(1 << j)
                    elif pmode == 1:
                        ln.pin_out_oe = (ln.pin_out_oe & ~msk) | (val & msk)
                    elif pmode == 2:
                        ridx = val & 3
                        bit0 = ln.r[ridx] & 1
                        if is_oe == 0:
                            ln.pin_out_oe |= 1
                            ln.pin_out_val = (ln.pin_out_val & ~1) | bit0
                        else:
                            ln.pin_out_oe = (ln.pin_out_oe & ~1) | (bit0 ^ 1)
                            ln.pin_out_val &= ~1
                        if msk & 1:
                            ln.r[ridx] = (ln.r[ridx] >> 1) & 0xFFFF
                    elif pmode == 3:
                        ridx = val & 3
                        res = pl & msk
                        ln.r[ridx] = res
                        ln.flag_z = 1 if res == 0 else 0
                        ln.flag_n = 0

            elif op == 0x4:  # WAIT_EV
                to_en = (inst >> 11) & 1
                pol = (inst >> 9) & 3
                src = (inst >> 5) & 0xF
                opt = inst & 0x1F
                ev = False
                if src <= 3:
                    if opt & 1:
                        ev = bool(((rise >> src) | (fall >> src)) & 1)
                    elif pol == 0:
                        ev = ((pl >> src) & 1) == 0
                    elif pol == 1:
                        ev = ((pl >> src) & 1) == 1
                    elif pol == 2:
                        ev = ((rise >> src) & 1) == 1
                    else:
                        ev = ((fall >> src) & 1) == 1
                elif src == 4:
                    ev = (pl & 3) == 0
                elif src == 5:
                    ev = not ln.rx_fifo.empty
                elif src == 6:
                    ev = not ln.tx_fifo.full
                elif src == 7:
                    ev = ln.tx_busy == 0
                elif src == 8:
                    ev = bool(ln.sync_hit)
                elif src == 9:
                    ev = bool(ln.code_err)
                elif src == 10:
                    ev = bool(ln.stuff_err)
                elif src == 11:
                    ev = bool(ln.trig_flag)
                elif src == 12:
                    ev = (not ln.rx_fifo.empty) or bool(ln.code_err) or bool(ln.se0_det) or bool(ln.stuff_err)
                else:
                    ev = True

                to_hit = bool(to_en) and dl_reached
                if ev or to_hit:
                    ln.stamp = _lane_time & 0xFFFF
                    if opt & 2:
                        ln.dl = _lane_time & 0xFFFF
                    ln.flag_z = 1 if (not ev and to_hit) else 0
                    if src == 11 and ev:
                        ln.trig_flag = 0
                    ln.stalling = False
                else:
                    ln.stalling = True
                    advance = False

            elif op == 0x5:  # CSR_R
                rd = (inst >> 10) & 3
                csr = (inst >> 4) & 0xF
                res = ln.read_csr_with_pins(csr, pl, pop_rx=False)
                if csr == 13:
                    lane_rx_pop[i] = True
                ln.r[rd] = res
                ln.flag_z = 1 if res == 0 else 0
                ln.flag_n = (res >> 15) & 1

            elif op == 0x6:  # CSR_W
                rs = (inst >> 10) & 3
                imm_en = (inst >> 9) & 1
                csr = (inst >> 4) & 0xF
                imm4 = inst & 0xF
                if csr == 11 and (imm4 if imm_en else ln.r[rs]) == 0x4774:
                    print("DBG_CSRW11 step", self._step_n, "lane", i, "pc", ln.pc, "inst", hex(inst), "rs", rs, "imm_en", imm_en, "csr", csr, "imm4", imm4, "r", ln.r)
                lane_csr_writes[(i, csr)] = imm4 if imm_en else ln.r[rs]
                if csr == 13:
                    lane_rx_push[i] = True
                    rx_push_core_val[i] = lane_csr_writes[(i, csr)]
                elif csr == 12:
                    lane_tx_push[i] = True
                    tx_push_core_val[i] = lane_csr_writes[(i, csr)]

            elif op == 0x7:  # PKT_MEM
                is_wr = (inst >> 11) & 1
                auto_inc = (inst >> 10) & 1
                rd = (inst >> 8) & 3
                addr_r = (inst >> 6) & 3
                if ln.pkt_wait_read:
                    if self.pkt_rd_pending and self.pkt_rd_lane == i:
                        res = self.pkt_rd_data & 0xFFFF
                        ln.r[rd] = res
                        ln.flag_z = 1 if res == 0 else 0
                        ln.flag_n = (res >> 15) & 1
                        if auto_inc and addr_r != rd:
                            ln.r[addr_r] = (ln.r[addr_r] + 1) & 0xFFFF
                        ln.pkt_wait_read = False
                        self.pkt_rd_pending = False
                    else:
                        advance = False
                else:
                    pkt_reqs.append((i, is_wr, ln.r[addr_r] & 0x1FF, rd, auto_inc))
                    advance = False

            elif op == 0x8:  # FIFO / PIPE / TRIG
                fn = (inst >> 10) & 3
                rd = (inst >> 8) & 3
                tgt = (inst >> 6) & 3
                imm6 = inst & 0x3F
                if fn == 0:  # PUSH
                    if (imm6 & 1) and ln.tx_fifo.full:
                        advance = False
                    else:
                        tx_push_core_val[i] = ln.r[rd] & 0xFFFF
                        lane_tx_push[i] = True
                elif fn == 1:  # POP
                    if (imm6 & 1) and ln.rx_fifo.empty:
                        advance = False
                    else:
                        res = ln.rx_fifo.peek()
                        lane_rx_pop[i] = True
                        ln.r[rd] = res
                        ln.flag_z = 1 if res == 0 else 0
                        ln.flag_n = (res >> 15) & 1
                elif fn == 2:  # TRIG
                    if (imm6 & 2) == 0:
                        trig_sets.append(tgt)
                    if imm6 & 1:
                        self.irq_sticky |= 1 << i
                elif fn == 3:  # SEND
                    send_reqs.append((i, tgt, ln.r[rd], bool(imm6 & 1)))
                    if imm6 & 1:
                        advance = False  # resolved in router below
                    # Non-blocking SEND advances immediately; the
                    # router only records the (possibly dropped) push.

            elif op == 0x9:  # JMP
                ln.pc = inst & 0x1FF
                ln.inst_reg = ln.imem[ln.pc] & 0xFFFF
                advance = False

            elif op == 0xA:  # CALL
                ln.stack[ln.sp] = (ln.pc + 1) & 0x1FF
                ln.sp = (ln.sp + 1) & 3
                ln.pc = inst & 0x1FF
                ln.inst_reg = ln.imem[ln.pc] & 0xFFFF
                advance = False

            elif op == 0xB:  # SYS
                fn = (inst >> 10) & 3
                if fn == 0:  # RET
                    ln.sp = (ln.sp - 1) & 3
                    ln.pc = ln.stack[ln.sp] & 0x1FF
                    ln.inst_reg = ln.imem[ln.pc] & 0xFFFF
                    advance = False
                elif fn == 1:  # HALT
                    # lane_core registers halted_pulse on this edge;
                    # host_if applies it on the next posedge (see the
                    # pulse application in step(), after SPI).
                    ln.pc = (ln.pc + 1) & 0x1FF
                    ln.state = 0
                    ln.halt_pulse_pending = True
                    ln.halt_capture_pending = True
                    advance = False
                elif fn == 3:  # IRQ
                    self.irq_sticky |= 1 << i

            elif op == 0xC:  # Bcc
                cond = (inst >> 9) & 7
                off9 = inst & 0x1FF
                take = (
                    (cond == 0 and ln.flag_z == 1)
                    or (cond == 1 and ln.flag_z == 0)
                    or (cond == 2 and ln.flag_c == 1)
                    or (cond == 3 and ln.flag_c == 0)
                    or (cond == 4 and ln.flag_n == 1)
                    or (cond == 5 and ln.flag_n == 0)
                    or (cond == 6 and not ln.rx_fifo.empty)
                    or (cond == 7 and not ln.tx_fifo.full)
                )
                if take:
                    ln.pc = (ln.pc + off9) & 0x1FF
                    ln.inst_reg = ln.imem[ln.pc] & 0xFFFF
                    advance = False

            elif op == 0xD:  # DJNZ
                rd = (inst >> 10) & 3
                addr = inst & 0x1FF
                nxt = (ln.r[rd] - 1) & 0xFFFF
                ln.r[rd] = nxt
                ln.flag_z = 1 if nxt == 0 else 0
                ln.flag_n = (nxt >> 15) & 1
                if nxt != 0:
                    ln.pc = addr
                    ln.inst_reg = ln.imem[ln.pc] & 0xFFFF
                    advance = False

            elif op == 0xE:  # BPIN
                p = (inst >> 10) & 3
                pol = (inst >> 9) & 1
                if ((pl >> p) & 1) == pol:
                    ln.pc = inst & 0x1FF
                    ln.inst_reg = ln.imem[ln.pc] & 0xFFFF
                    advance = False

            elif op == 0xF:  # BSTAT
                f = (inst >> 9) & 7
                take = (
                    (f == 0 and ln.flag_late == 1)
                    or (f == 1 and ln.sync_hit == 1)
                    or (f == 2 and ln.code_err == 1)
                    or (f == 3 and ln.stuff_err == 1)
                    or (f == 4 and ln.se0_det == 1)
                    or (f == 5 and ln.tx_busy == 1)
                    or (f == 6 and dl_reached)
                    or (f == 7 and ln.trig_flag == 1)
                )
                if take:
                    if f == 7:
                        ln.trig_flag = 0
                    ln.pc = inst & 0x1FF
                    ln.inst_reg = ln.imem[ln.pc] & 0xFFFF
                    advance = False

            ln.rise_sticky |= rise; ln.fall_sticky |= fall; ln.pin_prev = pl
            if advance:
                ln.pc = (ln.pc + 1) & 0x1FF
                ln.inst_reg = ln.imem[ln.pc] & 0xFFFF

        # 5. Stream router: Packet SRAM Port B arbiter
        if not rd_pending_at_start and pkt_reqs:
            req_map = {r[0]: r for r in pkt_reqs}
            for off in range(4):
                w = (self.rr_ptr + off) & 3
                if w in req_map:
                    _, is_wr, addr, rd, auto_inc = req_map[w]
                    ln = self.lanes[w]
                    self.rr_ptr = (w + 1) & 3
                    if is_wr:
                        self.pkt_sram[addr] = ln.r[rd] & 0xFFFF
                        if auto_inc:
                            inst = ln.inst_reg
                            addr_r = (inst >> 6) & 3
                            ln.r[addr_r] = (ln.r[addr_r] + 1) & 0xFFFF
                        ln.pc = (ln.pc + 1) & 0x1FF
                        ln.inst_reg = ln.imem[ln.pc] & 0xFFFF
                    else:
                        self.pkt_rd_pending = True
                        self.pkt_rd_lane = w
                        self.pkt_rd_data = self.pkt_sram[addr] & 0xFFFF
                        ln.pkt_wait_read = True
                    break

        # 6. Stream router: SEND and background pipes (pre-edge state).
        # Record ext pushes / pipe pops; FIFO arbitration below commits
        # them using pre-edge counts.
        targeted = [False] * 4
        for l_idx, tgt, val, blocking in sorted(send_reqs, key=lambda x: x[0]):
            if not targeted[tgt] and not self.lanes[tgt].tx_fifo.full:
                tx_push_ext_val[tgt] = val & 0xFFFF
                targeted[tgt] = True
                lane_tx_push[tgt] = True
                if blocking:  # blocking SEND acked; advance now
                    ln = self.lanes[l_idx]
                    ln.pc = (ln.pc + 1) & 0x1FF
                    ln.inst_reg = ln.imem[ln.pc] & 0xFFFF

        for src in range(4):
            s_ln = self.lanes[src]
            if not s_ln.pipe_rx_en or s_ln.rx_fifo.empty:
                continue
            dst = (pipe_cfg_pre >> (src * 2)) & 3
            d_ln = self.lanes[dst]
            if not d_ln.pipe_tx_en or d_ln.tx_fifo.full or targeted[dst]:
                continue
            tx_push_ext_val[dst] = s_ln.rx_fifo.peek()
            targeted[dst] = True
            lane_tx_push[dst] = True
            pipe_rx_pop[src] = True

        # Effective CSR writes (core wins over host), and CSR 6
        # strobes derived from them.  Host region-1 writes are
        # sampled on this edge from _deferred_now (registered on
        # the completing edge of the previous step), after the lane
        # loop has sampled pre-edge state.  Reset priority is
        # evaluated here, at the sampling edge: if soft_rst is
        # active this step (reset_pending_pre), the reset branch
        # wins over the host CSR block, so the write is dropped
        # (e.g. a CSR14 write registered one edge before a
        # LANE_RESET pulse).  A write completing on a step where a
        # reset is being consumed was registered that step and is
        # sampled next step, after the reset, so it survives.
        eff_csr: dict = {}
        for _entry in _deferred_now:
            if len(_entry) == 4:
                _l, _c, _v, _drop_at_write = _entry
            else:  # legacy tuple without write-edge decision
                _l, _c, _v = _entry
                _drop_at_write = reset_pending_pre[_l]
            if _drop_at_write:
                continue
            eff_csr[(_l, _c)] = _v
            if _c == 12:
                tx_push_host_val[_l] = _v & 0xFFFF
            elif _c == 13:
                rx_push_host_val[_l] = _v & 0xFFFF
        for (_l, _c), _v in lane_csr_writes.items():
            if not reset_pending_pre[_l]:
                eff_csr[(_l, _c)] = _v
        phy_rst_on_edge = [False] * 4; tx_flush_on_edge = [False] * 4
        rx_flush_on_edge = [False] * 4; clr_err_on_edge = [False] * 4
        crc_state_wr = [False] * 4
        for (_l, _c), _v in eff_csr.items():
            if _c == 6:
                phy_rst_on_edge[_l] = bool((_v >> 2) & 1)
                tx_flush_on_edge[_l] = bool((_v >> 3) & 1)
                rx_flush_on_edge[_l] = bool((_v >> 4) & 1)
                clr_err_on_edge[_l] = bool((_v >> 5) & 1)
            elif _c in (10, 11):
                crc_state_wr[_l] = True

        # PHY edge update from pre-edge snapshots (skipped for
        # soft-resetting lanes, already reset_state()d above).
        match_cleared = [False] * 4
        for i in range(4):
            if reset_pending_pre[i]:
                continue
            match_cleared[i] = self._step_phy(
                self.lanes[i], phy_snaps[i], pl_arr[i], rise_arr[i],
                fall_arr[i], manual_crc_step[i], phy_rst_on_edge[i],
                rx_flush_on_edge[i])

        # CRC commit from pre-edge pulses (manual > tx_crc > rx_crc;
        # suppressed by a CRC state write).  Uses snapshot CRC params.
        for i in range(4):
            if reset_pending_pre[i]:
                continue
            if crc_state_wr[i]:
                continue
            _snap = phy_snaps[i]; _ln = self.lanes[i]
            if manual_crc_step[i] is not None:
                _ln.crc_state = _ln._crc_step_snap(manual_crc_step[i], _snap["stuff_cfg"], _snap["crc_poly"], _snap["crc_state"])
            elif prev_tx_crc_en[i]:
                _ln.crc_state = _ln._crc_step_snap(prev_tx_crc_bit[i], _snap["stuff_cfg"], _snap["crc_poly"], _snap["crc_state"])
            elif prev_rx_crc_en[i]:
                _ln.crc_state = _ln._crc_step_snap(prev_rx_crc_bit[i], _snap["stuff_cfg"], _snap["crc_poly"], _snap["crc_state"])

        # FIFO arbitration on pre-edge counts.  TX push: core > ext >
        # host.  RX push: PHY rx_push_en (!se0) > core CSR > host CSR.
        # RX pop: core > pipe > host, once.  Flush overrides all.
        def _fifo_commit(fifo, push_val, do_push, do_pop):
            if push_val is not None and do_push:
                fifo.buf[fifo.wr] = push_val & 0xFFFF
                fifo.wr = (fifo.wr + 1) & 3
            if do_pop:
                fifo.rd = (fifo.rd + 1) & 3
            fifo.cnt += (1 if (push_val is not None and do_push) else 0) - (1 if do_pop else 0)

        for i in range(4):
            if reset_pending_pre[i]:
                # Soft reset consumed this step: all other FIFO
                # traffic (PHY pop/push pulses, lane, ext, pipe)
                # is suppressed by the reset branch in RTL.  A
                # host CSR 12/13 write completing on this edge,
                # however, registers host_csr_wr and is sampled
                # on the next edge, after the reset, so push it
                # into the freshly cleared FIFO only.
                if tx_push_host_val[i] is not None:
                    self.lanes[i].tx_fifo.push(tx_push_host_val[i])
                if rx_push_host_val[i] is not None:
                    self.lanes[i].rx_fifo.push(rx_push_host_val[i])
                continue
            _ln = self.lanes[i]; _snap = phy_snaps[i]
            if tx_flush_on_edge[i]:
                _ln.tx_fifo.reset()
            else:
                _pv = tx_push_core_val[i] if tx_push_core_val[i] is not None else (
                    tx_push_ext_val[i] if tx_push_ext_val[i] is not None else tx_push_host_val[i])
                _pop_tx = prev_tx_pop_en[i] and _snap["tx_cnt_fifo"] > 0
                _fifo_commit(_ln.tx_fifo, _pv,
                             _pv is not None and _snap["tx_cnt_fifo"] < 4,
                             _pop_tx)
            if rx_flush_on_edge[i]:
                _ln.rx_fifo.reset()
            else:
                _phy_push = prev_rx_push_en[i] and not se0_pre[i] and not ((reset_lanes[0] >> i) & 1)
                if _phy_push:
                    _pv = prev_rx_push_data[i]
                elif rx_push_core_val[i] is not None:
                    _pv = rx_push_core_val[i]
                else:
                    _pv = rx_push_host_val[i]
                _any_push = _phy_push or rx_push_core_val[i] is not None or rx_push_host_val[i] is not None
                pass
                _pop = (lane_rx_pop[i] or pipe_rx_pop[i] or host_rx_pop[i]) and _snap["rx_cnt_fifo"] > 0
                if _any_push and _snap["rx_cnt_fifo"] >= 4:
                    _ln.rx_ovf = 1
                _fifo_commit(_ln.rx_fifo, _pv,
                             _pv is not None and _snap["rx_cnt_fifo"] < 4, _pop)

        # CLR_ERR clears sticky errors after the PHY/FIFO edge update,
        # so a CLR_ERR write wins over same-edge PHY/FIFO sticky sets,
        # except SE0: spec 6.4 says SE0_DET overrides CLR_ERR when
        # se0_active on the same cycle, and LATE set by the lane this
        # cycle wins over phy_clr_late in lane_core.v.
        for i in range(4):
            if clr_err_on_edge[i]:
                _ln = self.lanes[i]
                _ln.sync_hit = 0; _ln.stuff_err = 0; _ln.code_err = 0
                if not se0_pre[i]:
                    _ln.se0_det = 0
                _ln.rx_ovf = 0
                if not late_set[i]:
                    _ln.flag_late = 0
                _ln.rx_push_en = False; _ln.rx_push_data = 0

        # Consume host writes queued on the previous completing edge:
        # imem/pkt only (region-1 CSR writes were sampled above via
        # _deferred_now / eff_csr, one edge after completing).
        for entry in self.pending_writes:
            if entry[0] == "imem":
                _, _l, _a, _v = entry
                self.lanes[_l].imem[_a & 0x1FF] = _v
            elif entry[0] == "pkt":
                _, _a, _v = entry
                self.pkt_sram[_a & 0x1FF] = _v
        self.pending_writes = new_pending

        # Apply effective lane CSR writes (except FIFO pushes, already
        # arbitrated, and except CSR 6 strobes handled above; write_csr
        # CSR 6 now only sets the held enable bits).  A sync-match
        # MATCH_EN clear wins over a simultaneous CSR 5 write.
        for (_l, _c), _v in eff_csr.items():
            if _c in (12, 13):
                continue
            if _c == 0:
                self._pm_applied[_l] = self.time_cnt
            if _c in (10, 11) and _l == 0:
                self._last_crc_write = (self._step_n, _c, _v, self.lanes[_l].crc_state)
            self.lanes[_l].write_csr(_c, _v)
            if _c == 2:
                # RTL: rise/fall sticky <= (sticky & ~clr) | pin_rise/fall
                # for the same cycle; the clear must not erase this
                # cycle's edge.
                self.lanes[_l].rise_sticky |= rise_arr[_l]
                self.lanes[_l].fall_sticky |= fall_arr[_l]
        for i in range(4):
            if match_cleared[i]:
                self.lanes[i].stuff_cfg &= ~(1 << 14)

        # 9. Inter-lane trigger pulses (TRIG instructions and TRIG_FORCE
        #    global register) land on this edge; lanes sampled their
        #    pre-edge trig_flag above.
        for tgt in trig_sets:
            self.lanes[tgt].trig_flag = 1
        for i in range(4):
            if (trig_force[0] >> i) & 1:
                self.lanes[i].trig_flag = 1

        # 10. Global time counter.  A TIME_NOW write completing in
        #     this step only registers time_wr_en (host_if); pin_matrix
        #     loads time_now on the *following* edge, so queue the
        #     write and apply it at the end of the next step.  Lanes
        #     in the next step therefore see the pre-write increment,
        #     and the written value first appears in the step after.
        if self._time_wr_queue:
            self.time_cnt = self._time_wr_queue.pop(0) & 0xFFFF
            if time_write:
                self._time_wr_queue.append(time_write[-1] & 0xFFFF)
        elif time_write:
            self._time_wr_queue.append(time_write[-1] & 0xFFFF)
            self.time_cnt = (self.time_cnt + 1) & 0xFFFF
        else:
            self.time_cnt = (self.time_cnt + 1) & 0xFFFF

        # 11. Loopback and uo_out[4:2] readback
        lb = 0
        for k in range(8):
            bit = 0 if ((uio_oe >> k) & 1) and (((uio_out >> k) & 1) == 0) else 1
            lb |= bit << k
        self.loopback_val = lb
        self.uo_rb = (uo_out >> 2) & 0x7

        if 3600 <= self._step_n <= 3615:
            print("DBG_END step", self._step_n, "lane0 crc", hex(self.lanes[0].crc_state), "poly", hex(self.lanes[0].crc_poly), "stuff", hex(self.lanes[0].stuff_cfg), "tx_en_pulse", self.lanes[0].tx_crc_step_en, self.lanes[0].tx_crc_step_bit, "rx_en_pulse", self.lanes[0].rx_crc_step_en, self.lanes[0].rx_crc_step_bit, "manual?", manual_crc_step[0], "last_crc_wr", self._last_crc_write)
        # 12. Advance synchronizers and edge detectors at the end of
        # the step.  cs_n_prev / sck_prev take the start-of-step
        # synchronized values (the cs_n_s / sck_s sampled above), and
        # both chains register the raw inputs presented this step.
        self.cs_n_prev = cs_n_s
        self.sck_prev = sck_s
        self.ui_s2 = self.ui_s1
        self.ui_s1 = ui_in
        self.uio_s2 = self.uio_s1
        self.uio_s1 = uio_in

        return {"uo_out": uo_out, "uio_out": uio_out, "uio_oe": uio_oe}


# ---------------------------------------------------------------------------
# Stimulus generator (contract promise 6).  Deterministic in `seed`; produces
# spec-legal pin sequences that program the chip over the host SPI port (a
# random lane program, sometimes cut-off or nonsensical, plus lane CSR,
# packet-SRAM and global register settings), start the lanes, and then keep
# the external pins and the host bus active while they run.  SCK never exceeds
# clk/4 and only written SRAM locations are ever read or executed.
# ---------------------------------------------------------------------------

def _g_ldi(rng):
    return 0x1000 | (rng.randrange(4) << 10) | (rng.randrange(4) << 8) | rng.randrange(256)


def _g_alu(rng):
    fn = rng.choice([0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 0xA, 0xB, 0xC, 0xD, 0xE, 0xF])
    return ((rng.randrange(4) << 10) | (rng.randrange(4) << 8)
            | (fn << 4) | rng.randrange(16))


def _g_time(rng):
    return 0x2000 | (rng.randrange(4) << 10) | (rng.randrange(4) << 8) | rng.randrange(256)


def _g_pin(rng):
    return (0x3000 | (rng.randrange(2) << 11) | (rng.randrange(2) << 10)
            | (rng.randrange(4) << 8) | (rng.randrange(16) << 4) | rng.randrange(16))


def _g_waitev(rng):
    return (0x4000 | (rng.randrange(2) << 11) | (rng.randrange(4) << 9)
            | (rng.randrange(16) << 5) | rng.randrange(32))


def _g_csr_r(rng):
    return 0x5000 | (rng.randrange(4) << 10) | (rng.randrange(16) << 4)


def _g_csr_w(rng):
    return (0x6000 | (rng.randrange(4) << 10) | (rng.randrange(2) << 9)
            | (rng.randrange(16) << 4) | rng.randrange(16))


def _g_fifo(rng):
    return (0x8000 | (rng.randrange(4) << 10) | (rng.randrange(4) << 8)
            | (rng.randrange(4) << 6) | rng.randrange(64))


def _g_sys(rng):
    return 0xB000 | (rng.choice([0, 1, 2, 3]) << 10)


def _g_branch(rng, pc, n):
    """Control-flow instruction whose target stays inside the written program."""
    op = rng.choice([0x9, 0xA, 0xC, 0xD, 0xE, 0xF])
    tgt = rng.randrange(n)
    if op in (0x9, 0xA):
        return (op << 12) | tgt
    if op == 0xC:
        return 0xC000 | (rng.randrange(8) << 9) | ((tgt - pc) & 0x1FF)
    if op == 0xD:
        return 0xD000 | (rng.randrange(4) << 10) | tgt
    if op == 0xE:
        return 0xE000 | (rng.randrange(4) << 10) | (rng.randrange(2) << 9) | tgt
    return 0xF000 | (rng.randrange(8) << 9) | tgt


def _g_inst(rng, pc, n):
    k = rng.randrange(11)
    if k == 0:
        return _g_ldi(rng)
    if k in (1, 2):
        return _g_alu(rng)
    if k == 3:
        return _g_time(rng)
    if k == 4:
        return _g_pin(rng)
    if k == 5:
        return _g_waitev(rng)
    if k == 6:
        return _g_csr_r(rng)
    if k == 7:
        return _g_csr_w(rng)
    if k == 8:
        return _g_fifo(rng)
    if k == 9:
        return _g_sys(rng)
    return _g_branch(rng, pc, n)


def _g_program(rng):
    """A random lane program; the PC can never leave the written words.

    Instruction 0 always drives P2 high (push-pull) so that a running lane
    visibly drives an external pin; the trailing JMP keeps the PC inside the
    written words.
    """
    r = rng.random()
    if r < 0.15:
        n = rng.randint(2, 4)                      # cut-off short program
    elif r < 0.30:
        n = rng.randint(6, 12)                     # nonsensical random words
        prog = [0x3044]
        for pc in range(1, n - 1):
            w = rng.randrange(0x10000)
            op = (w >> 12) & 0xF
            if op == 0x7:
                w = 0xB800                         # keep Port B idle: NOP
            elif op in (0x9, 0xA, 0xD, 0xE, 0xF):
                w = (w & ~0x1FF) | rng.randrange(n)
            elif op == 0xC:
                w = (w & ~0x1FF) | ((rng.randrange(n) - pc) & 0x1FF)
            prog.append(w)
        prog.append(0x9000)                        # JMP 0: stay in written memory
        return prog
    else:
        n = rng.randint(4, 10)
    prog = [0x3044] + [_g_inst(rng, pc, n) for pc in range(1, n - 1)]
    prog.append(0x9000 | rng.randrange(n))         # trailing JMP loop
    return prog


def _g_lane_csrs(rng):
    """CSR 0..6 and CSR 7..11 write data for one lane."""
    pins = rng.sample(range(14), 4)
    pin_map = pins[0] | (pins[1] << 4) | (pins[2] << 8) | (pins[3] << 12)
    period = rng.choice([0, 1, 1, 2, 2, 3, 4, 5, 8])
    dpll = (period << 4) | rng.randrange(16)
    phy = (rng.randrange(8)                        # LINE_MODE (6..7 = NRZ)
           | (rng.randrange(4) << 3)               # PIN_DRIVE
           | (rng.randrange(4) << 5)               # SYNC_MODE
           | (rng.randrange(2) << 7)               # LSB_FIRST
           | (rng.randrange(2) << 8)               # CPOL
           | (rng.randrange(2) << 9)               # CPHA
           | (rng.randrange(2) << 11)              # AUTO_CRC_TX
           | (rng.randrange(2) << 12)              # AUTO_CRC_RX
           | (rng.randrange(2) << 13)              # DIFF_RX
           | (rng.randrange(2) << 14)              # RX_ON_P0
           | (rng.randrange(2) << 15))             # FORCE_SE0 (DUPLEX left 0)
    stuff = (rng.choice([0, 0, 1, 2, 3, 5, 7])     # STUFF_LEN
             | (rng.randrange(2) << 3)              # STUFF_MODE
             | (rng.choice([0, 3, 7, 7, 15]) << 4)  # WORD_BITS
             | (rng.randrange(2) << 8)              # CRC_DIR
             | (rng.choice([0, 7, 15, 31]) << 9)    # CRC_WIDTH
             | (rng.randrange(2) << 14))            # MATCH_EN
    phy_ctrl = rng.randrange(0x100)
    csrs_a = [pin_map, rng.randrange(0x100), rng.randrange(0x1000),
              dpll, phy, stuff, phy_ctrl]
    crc_poly = rng.randrange(0x100000000)
    crc_state = rng.randrange(0x100000000)
    csrs_b = [(rng.randrange(256) << 8) | rng.randrange(256),
              crc_poly & 0xFFFF, (crc_poly >> 16) & 0xFFFF,
              crc_state & 0xFFFF, (crc_state >> 16) & 0xFFFF]
    return csrs_a, csrs_b


def inputs(seed: int, cycles: int):
    """Yield `cycles` input dicts (ui_in, uio_in, ena) for one round.

    Deterministic in `seed`.  Most rounds program the chip through the host
    SPI port - a random lane program (sometimes cut-off or nonsensical) plus
    lane CSR, packet-SRAM and global register settings - start the lanes, and
    then keep the pins and the host bus active while they run.
    """
    rng = random.Random(seed)
    cycles = int(cycles)
    if cycles < 0:
        raise ValueError("cycles must be non-negative")

    def round_stream():
        """Infinite deterministic round; `cycles` only truncates it, so
        inputs(seed, n) is always a prefix of inputs(seed, m) for n < m."""
        st = {"uio": rng.randrange(256), "hi": rng.randrange(32)}

        def tick(cs_n, sck, mosi):
            r = rng.random()
            if r < 0.25:
                st["uio"] = rng.randrange(256)
            elif r < 0.40:
                st["uio"] ^= 1 << rng.randrange(8)
            if rng.random() < 0.15:
                st["hi"] = rng.randrange(32)
            ena = 1 if rng.random() < 0.97 else 0
            ui = (cs_n & 1) | ((sck & 1) << 1) | ((mosi & 1) << 2) | (st["hi"] << 3)
            return {"ui_in": ui & 0xFF, "uio_in": st["uio"] & 0xFF, "ena": ena}

        def idle(n):
            for _ in range(max(0, int(n))):
                yield tick(1, 0, rng.randrange(2))

        def spi_word(word):
            for b in range(15, -1, -1):
                bit = (word >> b) & 1
                for _ in range(2):
                    yield tick(0, 0, bit)
                for _ in range(2):
                    yield tick(0, 1, bit)

        def spi_txn(words):
            for _ in range(3):
                yield tick(0, 0, 0)
            for w in words:
                yield from spi_word(w & 0xFFFF)
            for _ in range(2):
                yield tick(0, 0, 0)
            for _ in range(3):
                yield tick(1, 0, 0)

        def cost(nwords):
            return 8 + 64 * nwords

        # ---- programming plan (fixed budget, independent of `cycles`) -----
        PROG_BUDGET = 2200
        entries = []          # SPI transactions, in emission order
        spent = 0
        accepted = []         # lanes whose IMEM write fits in the budget
        lanes = rng.sample(range(4), rng.choice([1, 1, 2, 2, 3]))
        for lane in lanes:
            prog = _g_program(rng)
            w = [0x8000 | ((4 + lane) << 12)] + prog
            c = cost(len(w))
            if spent + c + cost(2) <= PROG_BUDGET:
                entries.append(w)
                spent += c
                accepted.append(lane)
        run_mask = 0
        for l in accepted:
            run_mask |= 1 << l
        entries.append([0x8000, run_mask])          # LANE_RUN, right after IMEM
        spent += cost(2)
        for lane in accepted:
            csrs_a, csrs_b = _g_lane_csrs(rng)
            base = 0x8000 | 0x1000 | (lane << 10)
            for w in ([base] + csrs_a, [base | 7] + csrs_b):
                c = cost(len(w))
                if spent + c <= PROG_BUDGET:
                    entries.append(w)
                    spent += c
            for csr in (12, 13):
                if rng.random() < 0.5:
                    w = [base | csr, rng.randrange(0x10000)]
                    if spent + cost(2) <= PROG_BUDGET:
                        entries.append(w)
                        spent += cost(2)
            # IMEM read: returns 0 while the lane runs, else written words;
            # the prefetch of addr 1 is written too (programs have >= 2 words)
            w = [((4 + lane) << 12), 0, 0]
            if spent + cost(3) <= PROG_BUDGET:
                entries.append(w)
                spent += cost(3)
        # shared packet SRAM port A (generated programs never use port B)
        n_pkt = rng.choice([0, 2, 4, 6])
        if n_pkt:
            data = [rng.randrange(0x10000) for _ in range(n_pkt)]
            w = [0x8000 | 0x2000] + data
            if spent + cost(len(w)) <= PROG_BUDGET:
                entries.append(w)
                spent += cost(len(w))
                w = [0x2000, 0, 0]                 # read addr 0, prefetch addr 1
                if spent + cost(3) <= PROG_BUDGET:
                    entries.append(w)
                    spent += cost(3)
        for addr in (2, 3):                        # PIPE_CFG, IRQ_CTRL
            w = [0x8000 | addr, rng.randrange(0x10000)]
            if spent + cost(2) <= PROG_BUDGET:
                entries.append(w)
                spent += cost(2)
        if rng.random() < 0.5:                     # TIME_NOW
            w = [0x8008, rng.randrange(0x10000)]
            if spent + cost(2) <= PROG_BUDGET:
                entries.append(w)
                spent += cost(2)
        if rng.random() < 0.4:                     # TRIG_FORCE
            w = [0x800B, rng.randrange(16)]
            if spent + cost(2) <= PROG_BUDGET:
                entries.append(w)
                spent += cost(2)

        # ---- emit the plan ------------------------------------------------
        yield from idle(rng.randint(3, 6))
        for words in entries:
            yield from spi_txn(words)
            yield from idle(rng.randint(1, 4))

        # ---- run phase (infinite): pins + host traffic while lanes run ----
        while True:
            if rng.random() < 0.45:
                yield from idle(rng.randint(3, 30))
                continue
            choice = rng.random()
            words = None
            if choice < 0.35:
                # read burst over global registers or lane CSRs (defined)
                if rng.random() < 0.5:
                    cmd = rng.choice([0, 0, 3, 8, 9, 10, 4, 5, 6, 7])
                else:
                    cmd = 0x1000 | (rng.randrange(4) << 10) | rng.randrange(16)
                words = [cmd] + [0] * rng.choice([2, 3, 4])
            elif choice < 0.75:
                # write burst: global registers (never the PC registers) or a CSR
                if rng.random() < 0.5:
                    addr = rng.choice([0, 1, 2, 3, 8, 11])
                    if addr == 0:
                        mask = 0
                        for l in accepted:
                            if rng.random() < 0.5:
                                mask |= 1 << l
                        words = [0x8000, mask]
                    else:
                        words = [0x8000 | addr, rng.randrange(0x10000)]
                else:
                    words = [0x8000 | 0x1000 | (rng.randrange(4) << 10) | rng.randrange(16),
                             rng.randrange(0x10000)]
            if words is None:
                yield from idle(rng.randint(3, 30))
                continue
            yield from spi_txn(words)
            yield from idle(rng.randint(1, 5))

    stream = round_stream()
    for _ in range(cycles):
        yield next(stream)
