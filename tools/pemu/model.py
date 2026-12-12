"""
model.py -- cycle-accurate golden model of PEMU (docs/isa.md, docs/registers.md).

WHY THIS FILE EXISTS
    The RTL is checked against this model clock by clock (test/test_lockstep.py),
    and protocol programs are developed against it before any RTL runs.
    It is written as a direct mirror of src/pemu_engine.v and src/pemu_core.v:
    every clock, `Engine.step()` computes the next state from the current state
    (like the RTL's always @* block) and `commit()` copies it (like the clocked
    block). Keep the two in sync: a change to the spec changes both.

USAGE
    chip = Chip()
    chip.write(0x80, word)      # load instruction memory
    chip.write(0x02, 0x0001)    # enable engine 0
    chip.clock(pads_in=0)       # advance one clock
"""

M16 = 0xFFFF


def lomask(n):
    """Mask with the low n bits set (n = 0..16)."""
    return M16 if n >= 16 else (1 << n) - 1


def bitrev16(v):
    """Reverse the 16 bits of v (MOV '::' operation)."""
    return int(f"{v & M16:016b}"[::-1], 2)


def rotr8(v, s):
    """Rotate the 8-bit window right by s, so bit 0 is window pin s."""
    v &= 0xFF
    return ((v >> s) | (v << (8 - s))) & 0xFF


def crc_step(c, d, poly, lm1):
    """One serial CRC step (docs/isa.md 6.4)."""
    fb = ((c >> lm1) & 1) ^ d
    return ((c << 1) ^ (poly if fb else 0)) & lomask(lm1 + 1)


class EngineCfg:
    """Per-engine configuration, decoded from the register file fields."""

    def __init__(self):
        self.clkdiv_int = 1
        self.clkdiv_frac = 0
        self.execctrl = 0x03E0
        self.shiftctrl = 0x000C
        self.pinctrl = 0
        self.pinctrl2 = 0
        self.progbase = 0
        self.toolcfg = 0
        self.crc_poly = 0
        self.crc_init = 0
        self.match_val = 0
        self.match_mask = 0
        self.edgectrl = 0

    # ---- field accessors, named as in docs/registers.md -------------------
    wrap_bottom = property(lambda s: s.execctrl & 31)
    wrap_top = property(lambda s: (s.execctrl >> 5) & 31)
    side_en = property(lambda s: (s.execctrl >> 10) & 1)
    side_pindir = property(lambda s: (s.execctrl >> 11) & 1)
    jmp_sel = property(lambda s: (s.execctrl >> 12) & 7)
    status_sel = property(lambda s: (s.execctrl >> 15) & 1)
    autopush = property(lambda s: s.shiftctrl & 1)
    autopull = property(lambda s: (s.shiftctrl >> 1) & 1)
    in_shiftdir = property(lambda s: (s.shiftctrl >> 2) & 1)
    out_shiftdir = property(lambda s: (s.shiftctrl >> 3) & 1)
    push_thr = property(lambda s: ((s.shiftctrl >> 4) & 15) or 16)
    pull_thr = property(lambda s: ((s.shiftctrl >> 8) & 15) or 16)
    status_n = property(lambda s: (s.shiftctrl >> 12) & 7)
    out_base = property(lambda s: s.pinctrl & 7)
    out_count = property(lambda s: (s.pinctrl >> 3) & 15)
    set_base = property(lambda s: (s.pinctrl >> 7) & 7)
    set_count = property(lambda s: (s.pinctrl >> 10) & 7)
    sideset_base = property(lambda s: (s.pinctrl >> 13) & 7)
    sideset_count = property(lambda s: s.pinctrl2 & 7)
    in_base = property(lambda s: (s.pinctrl2 >> 3) & 7)
    jmp_pin = property(lambda s: (s.pinctrl2 >> 6) & 7)
    winbase = property(lambda s: (s.pinctrl2 >> 9) & 31)
    crc_lm1 = property(lambda s: s.toolcfg & 15)
    crc_align = property(lambda s: (s.toolcfg >> 4) & 1)
    line_mode = property(lambda s: (s.toolcfg >> 5) & 3)
    stuff_lim = property(lambda s: ((s.toolcfg >> 7) & 7) or 8)
    stuff_mode = property(lambda s: (s.toolcfg >> 10) & 1)
    stuff_pol = property(lambda s: (s.toolcfg >> 11) & 1)
    edge_pin = property(lambda s: (s.toolcfg >> 12) & 7)
    edge_period = property(lambda s: (s.toolcfg >> 15) & 1)
    edge_mode = property(lambda s: s.edgectrl & 3)


class Engine:
    """One engine: architectural state + the per-clock next-state function."""

    STATE = ("pc ir refetch x y isr osr isr_cnt osr_cnt delay exec_pend "
             "irq_hold div_cnt div_acc crc crc_en stuff_en line_en run last err "
             "line edge_ctr stamp edge_flag edge_prev pins_out pins_oe tick_ge").split()

    def __init__(self, eid):
        self.id = eid
        self.cfg = EngineCfg()
        self.txf, self.rxf = [], []          # FIFOs as Python lists (head = [0])
        self.pins_out = self.pins_oe = 0
        self.div_cnt = self.div_acc = 0
        self.tick_ge = 1                     # reset: div_cnt 0, CLKDIV 1.0
        self.ir = 0
        self.stats_exec = 0                  # completed instructions (coverage)
        self.op_hist = [0] * 8               # completed instructions per opcode
        self.reset_internal()

    def reset_internal(self):
        """State cleared by reset and by RESTART (not pins, FIFOs or divider)."""
        self.pc = 0
        self.refetch = 0
        self.x = self.y = self.isr = self.osr = 0
        self.isr_cnt, self.osr_cnt = 0, 16
        self.delay = 0
        self.exec_pend = 0
        self.irq_hold = 0
        self.crc = self.cfg.crc_init & lomask(self.cfg.crc_lm1 + 1)
        self.crc_en = self.stuff_en = self.line_en = 0
        self.run, self.last, self.err, self.line = 0, 1, 0, 1
        self.edge_ctr = self.stamp = self.edge_flag = self.edge_prev = 0

    def snapshot(self):
        """Architectural state as a dict, compared against the RTL."""
        d = {k: getattr(self, k) for k in self.STATE}
        d["tx_lvl"], d["rx_lvl"] = len(self.txf), len(self.rxf)
        return d

    # ---------------------------------------------------------------------
    def tflags(self):
        """Toolkit flags, indexed as WAIT FLAG (docs/isa.md 6.6)."""
        c = self.cfg
        return [
            int(((self.isr ^ c.match_val) & c.match_mask) == 0),
            int(self.stuff_en and self.run == c.stuff_lim),
            self.err,
            self.edge_flag,
            int(self.crc == 0),
            0, 0, 0,
        ]

    def step(self, en, restart, imem, win_in, gpio_all, irq_flags, force):
        """Compute the next state for one clock.

        Returns (fetch_addr, irq_set, irq_clr, pops, pushes) and stores the
        next state in self._n, to be applied by commit(). 'force' is the
        host-forced instruction or None. Pops/pushes are the engine-side FIFO
        actions; the host side is applied by the Chip in commit order.
        """
        c = self.cfg
        n = {k: getattr(self, k) for k in self.STATE}
        n["refetch"] = 0
        irq_set = irq_clr = 0
        do_push = do_pop = 0
        push_val = 0
        stamp_rd = 0

        crc_len = c.crc_lm1 + 1
        crc_mask = lomask(crc_len)
        crc_read = ((self.crc << (16 - crc_len)) & M16) if c.crc_align else self.crc
        tx_empty, rx_full = len(self.txf) == 0, len(self.rxf) == 4
        win_rot = rotr8(win_in, c.in_base)
        stuff_slot = self.stuff_en and self.run == c.stuff_lim
        tfl = self.tflags()
        jmp_cond = ((win_in >> c.jmp_pin) & 1) if c.jmp_sel == 0 else tfl[c.jmp_sel - 1]

        # ---- clock divider ------------------------------------------------
        acc_sum = self.div_acc + c.clkdiv_frac
        tick = bool(en and self.tick_ge)     # comparison precomputed in commit()
        # While disabled, a pending (host-forced) EXEC runs on the next clock.
        exec_now = not restart and ((tick and self.delay == 0 and not self.refetch)
                                    or (not en and self.exec_pend))

        n["delay"] = self.delay - 1 if (tick and self.delay != 0) else self.delay
        if tick:
            n["div_cnt"], n["div_acc"] = 0, acc_sum & 0xFF
        elif en:
            n["div_cnt"] = (self.div_cnt + 1) & M16

        # ---- decode ---------------------------------------------------------
        ins = self.ir                         # holds imem[pc] or an EXEC'd instruction
        exec_val, exec_load = self.ir, 0
        opc, dsf, f1, f2 = ins >> 13, (ins >> 8) & 31, (ins >> 5) & 7, ins & 31
        nbits = 16 if (f2 == 0 or f2 > 16) else f2
        ss = min(c.sideset_count, 5)
        dly = dsf & ((1 << (5 - ss)) - 1)
        ss_raw = dsf >> (5 - ss)
        ss_do = ss != 0 and (not c.side_en or (ss_raw >> (ss - 1)) & 1)
        ss_n = ss - 1 if c.side_en else ss
        irq_idx = ((f2 & 4) | ((f2 + self.id) & 3)) if f2 & 16 else f2 & 7
        tool_any = self.crc_en or self.stuff_en or self.line_en
        stream_in = opc == 2 and f1 == 0 and nbits == 1 and tool_any
        stream_out = opc == 3 and f1 == 0 and nbits == 1 and tool_any

        stall = jump = redirect = 0
        jtarget = f2
        complete = 0
        po, poe = self.pins_out, self.pins_oe

        def setbit(v, i, b):
            return (v & ~(1 << i)) | ((b & 1) << i)

        def line_code(bit):
            if self.line_en and c.line_mode == 1:
                return self.line if bit else self.line ^ 1
            if self.line_en and c.line_mode == 2:
                return self.line ^ 1 if bit else self.line
            return bit

        def stuff_count(b):
            if c.stuff_mode:
                return self.run + 1 if b == self.last else 1
            return self.run + 1 if b == c.stuff_pol else 0

        if exec_now:
            # -------------------------------------------------- JMP
            if opc == 0:
                if f1 == 0: jump = 1
                elif f1 == 1: jump = int(self.x == 0)
                elif f1 == 2: jump = int(self.x != 0); n["x"] = (self.x - 1) & M16
                elif f1 == 3: jump = int(self.y == 0)
                elif f1 == 4: jump = int(self.y != 0); n["y"] = (self.y - 1) & M16
                elif f1 == 5: jump = int(self.x != self.y)
                elif f1 == 6: jump = jmp_cond
                else: jump = int(self.osr_cnt < c.pull_thr)
            # -------------------------------------------------- WAIT
            elif opc == 1:
                pol, srcsel = f1 >> 2, f1 & 3
                if srcsel == 0: stall = int(((gpio_all >> f2) & 1) != pol)
                elif srcsel == 1: stall = int(((win_rot >> (f2 & 7)) & 1) != pol)
                elif srcsel == 2:
                    stall = int(((irq_flags >> irq_idx) & 1) != pol)
                    if not stall and pol: irq_clr |= 1 << irq_idx
                else: stall = int(tfl[f2 & 7] != pol)
            # -------------------------------------------------- IN
            elif opc == 2:
                b = r = 0
                if stream_in:
                    r = win_rot & 1
                    if self.line_en and c.line_mode == 1: b = int(r == self.line)
                    elif self.line_en and c.line_mode == 2: b = int(r != self.line)
                    else: b = r
                if stream_in and stuff_slot:
                    sbit = (self.last ^ 1) if c.stuff_mode else (c.stuff_pol ^ 1)
                    if b != sbit: n["err"] = 1
                    n["run"] = 1 if c.stuff_mode else int(b == c.stuff_pol)
                    n["last"] = b
                    if self.line_en: n["line"] = r
                else:
                    src = {0: b if stream_in else win_rot, 1: self.x, 2: self.y, 3: 0,
                           4: crc_read, 5: self.stamp, 6: self.isr, 7: self.osr}[f1]
                    src &= lomask(nbits)
                    cnt_new = min(16, self.isr_cnt + nbits)
                    if nbits == 16: sh = src
                    elif c.in_shiftdir: sh = ((self.isr >> nbits) | (src << (16 - nbits))) & M16
                    else: sh = ((self.isr << nbits) | src) & M16
                    if c.autopush and cnt_new >= c.push_thr and rx_full:
                        stall = 1
                    else:
                        if c.autopush and cnt_new >= c.push_thr:
                            do_push, push_val = 1, sh
                            n["isr"], n["isr_cnt"] = 0, 0
                        else:
                            n["isr"], n["isr_cnt"] = sh, cnt_new
                        if f1 == 5: stamp_rd = 1
                        if stream_in:
                            if self.stuff_en:
                                n["run"], n["last"] = stuff_count(b), b
                            if self.crc_en: n["crc"] = crc_step(self.crc, b, c.crc_poly, c.crc_lm1)
                            if self.line_en: n["line"] = r
            # -------------------------------------------------- OUT
            elif opc == 3:
                if stream_out and stuff_slot:
                    sbit = (self.last ^ 1) if c.stuff_mode else (c.stuff_pol ^ 1)
                    n["run"] = 1 if c.stuff_mode else 0
                    n["last"] = sbit
                    lvl = line_code(sbit)
                    if self.line_en: n["line"] = lvl
                    po = setbit(po, c.out_base, lvl)
                else:
                    src, k = self.osr, self.osr_cnt
                    if c.autopull and self.osr_cnt >= c.pull_thr:
                        if tx_empty: stall = 1
                        else: src, k, do_pop = self.txf[0], 0, 1
                    if not stall:
                        if c.out_shiftdir:
                            data = src & lomask(nbits)
                            sh = 0 if nbits == 16 else src >> nbits
                        else:
                            data = src if nbits == 16 else src >> (16 - nbits)
                            sh = 0 if nbits == 16 else (src << nbits) & M16
                        n["osr"], n["osr_cnt"] = sh, min(16, k + nbits)
                        if stream_out:
                            b = data & 1
                            if self.stuff_en: n["run"], n["last"] = stuff_count(b), b
                            if self.crc_en: n["crc"] = crc_step(self.crc, b, c.crc_poly, c.crc_lm1)
                            lvl = line_code(b)
                            if self.line_en: n["line"] = lvl
                            po = setbit(po, c.out_base, lvl)
                        elif f1 == 0:
                            for i in range(min(c.out_count, 8)):
                                po = setbit(po, (c.out_base + i) % 8, data >> i)
                        elif f1 == 1: n["x"] = data
                        elif f1 == 2: n["y"] = data
                        elif f1 == 4:
                            for i in range(min(c.out_count, 8)):
                                poe = setbit(poe, (c.out_base + i) % 8, data >> i)
                        elif f1 == 5: redirect, jtarget = 1, data & 31
                        elif f1 == 6: n["isr"], n["isr_cnt"] = data, nbits
                        elif f1 == 7: exec_val = data
            # -------------------------------------------------- PUSH / PULL
            elif opc == 4:
                if not (f1 & 4):                                    # PUSH
                    if (f1 & 2) and self.isr_cnt < c.push_thr: pass
                    elif rx_full:
                        if f1 & 1: stall = 1
                        else: n["isr"], n["isr_cnt"] = 0, 0
                    else:
                        do_push, push_val = 1, self.isr
                        n["isr"], n["isr_cnt"] = 0, 0
                else:                                               # PULL
                    if (f1 & 2) and self.osr_cnt < c.pull_thr: pass
                    elif tx_empty:
                        if f1 & 1: stall = 1
                        else: n["osr"], n["osr_cnt"] = self.x, 0
                    else:
                        n["osr"], n["osr_cnt"], do_pop = self.txf[0], 0, 1
            # -------------------------------------------------- MOV
            elif opc == 5:
                lvl_sel = len(self.rxf) if c.status_sel else len(self.txf)
                src = {0: win_rot, 1: self.x, 2: self.y, 3: 0, 4: crc_read,
                       5: M16 if lvl_sel < c.status_n else 0,
                       6: self.isr, 7: self.osr}[f2 & 7]
                op = f2 >> 3
                if op == 1: src = ~src & M16
                elif op == 2: src = bitrev16(src)
                if f1 == 0:
                    for i in range(min(c.out_count, 8)):
                        po = setbit(po, (c.out_base + i) % 8, src >> i)
                elif f1 == 1: n["x"] = src
                elif f1 == 2: n["y"] = src
                elif f1 == 3: n["crc"] = src & crc_mask
                elif f1 == 4: exec_val = src
                elif f1 == 5: redirect, jtarget = 1, src & 31
                elif f1 == 6: n["isr"], n["isr_cnt"] = src, 0
                else: n["osr"], n["osr_cnt"] = src, 0
            # -------------------------------------------------- IRQ
            elif opc == 6:
                if f1 & 2: irq_clr |= 1 << irq_idx
                elif not self.irq_hold:
                    irq_set |= 1 << irq_idx
                    if f1 & 1: n["irq_hold"], stall = 1, 1
                else:
                    if (irq_flags >> irq_idx) & 1: stall = 1
                    else: n["irq_hold"] = 0
            # -------------------------------------------------- SET
            else:
                if f1 == 0:
                    for i in range(min(c.set_count, 5)):
                        po = setbit(po, (c.set_base + i) % 8, f2 >> i)
                elif f1 == 1: n["x"] = f2
                elif f1 == 2: n["y"] = f2
                elif f1 == 4:
                    for i in range(min(c.set_count, 5)):
                        poe = setbit(poe, (c.set_base + i) % 8, f2 >> i)
                elif f1 == 5:
                    n["crc_en"], n["stuff_en"], n["line_en"] = f2 & 1, (f2 >> 1) & 1, (f2 >> 2) & 1
                    if f2 & 8: n["crc"] = c.crc_init & crc_mask
                    if f2 & 16: n["run"], n["last"], n["err"], n["line"] = 0, 1, 0, 1

            # ---- side-set (wins over the instruction's pin writes) ---------
            if ss_do:
                for i in range(ss_n):
                    if c.side_pindir: poe = setbit(poe, (c.sideset_base + i) % 8, ss_raw >> i)
                    else: po = setbit(po, (c.sideset_base + i) % 8, ss_raw >> i)

            # ---- completion ----------------------------------------------------
            complete = not stall
            self.stats_exec += 1 if complete else 0
            self.op_hist[opc] += 1 if complete else 0
            if complete:
                if (opc == 3 and f1 == 7 and not stream_out) or (opc == 5 and f1 == 4):
                    n["delay"], n["exec_pend"], exec_load = 0, 1, 1
                else:
                    n["delay"], n["exec_pend"] = dly, 0

        # ---- next PC and prefetch address -------------------------------------
        if not complete or redirect: pc_n = self.pc
        elif jump: pc_n = jtarget
        elif self.exec_pend: pc_n = self.pc
        elif self.pc == c.wrap_top: pc_n = c.wrap_bottom
        else: pc_n = (self.pc + 1) & 31
        n["pc"] = jtarget if (complete and redirect) else pc_n
        n["refetch"] = int(bool(complete and redirect))
        if force is not None:
            n["exec_pend"], exec_val, exec_load = 1, force & M16, 1

        fetch_local = 0 if restart else (self.pc if self.refetch else pc_n)
        # Banked imem: engines 0-1 read bank 0 (words 0-31), 2-3 bank 1 (32-63).
        fetch_addr = ((self.id >> 1) << 5) | ((c.progbase + fetch_local) & 31)
        if restart: n["ir"] = imem[fetch_addr]
        elif exec_load: n["ir"] = exec_val
        elif n["exec_pend"]: n["ir"] = self.ir
        else: n["ir"] = imem[fetch_addr]
        n["pins_out"], n["pins_oe"] = po, poe

        # ---- edge timestamp unit -------------------------------------------------
        cur = (win_in >> c.edge_pin) & 1
        prev = self.edge_prev
        hit = ((c.edge_mode == 1 and cur and not prev) or (c.edge_mode == 2 and not cur and prev)
               or (c.edge_mode == 3 and cur != prev))
        n["edge_prev"] = cur
        if hit:
            n["stamp"], n["edge_flag"] = self.edge_ctr, 1
            n["edge_ctr"] = 1 if c.edge_period else (self.edge_ctr + 1) & M16
        else:
            n["edge_ctr"] = (self.edge_ctr + 1) & M16
            if stamp_rd: n["edge_flag"] = 0

        self._n = n
        self._restart = restart
        return fetch_addr, irq_set, irq_clr, do_pop and not restart, (push_val if do_push and not restart else None)

    def commit(self, div_restart, flush, host_push, host_pop, pop, push):
        """Apply the next state computed by step() (the RTL's clocked block)."""
        n = self._n
        if self._restart:
            ir, po, poe = n["ir"], self.pins_out, self.pins_oe
            dc, da = self.div_cnt, self.div_acc
            self.reset_internal()
            self.ir, self.pins_out, self.pins_oe = ir, po, poe
            self.div_cnt, self.div_acc = dc, da
        else:
            for k in self.STATE:
                setattr(self, k, n[k])
        if div_restart:
            self.div_cnt = self.div_acc = 0
        # Precompute 'div_cnt >= period - 1' for the next clock, with this
        # clock's configuration (like tick_ge in the RTL).
        c = self.cfg
        period = (c.clkdiv_int or 65536) + ((self.div_acc + c.clkdiv_frac) >> 8)
        self.tick_ge = int(self.div_cnt >= period - 1)
        # FIFOs: engine side and host side in the same clock.
        if flush:
            self.txf, self.rxf = [], []
            return
        tx_full_before, rx_empty_before = len(self.txf) == 4, len(self.rxf) == 0
        if pop:
            self.txf.pop(0)
        if host_push is not None and not tx_full_before:   # host write to a full FIFO is dropped
            self.txf.append(host_push & M16)
        if host_pop and not rx_empty_before:                # reading an empty FIFO pops nothing
            self.rxf.pop(0)
        if push is not None:
            self.rxf.append(push)


class Chip:
    """The whole core: engines, instruction memory, registers, GPIO, IRQs.

    The register bus is modelled like the RTL: at most one access per clock,
    applied at the clock edge. Call `clock()` once per clock.
    """

    def __init__(self):
        self.engines = [Engine(i) for i in range(4)]
        self.imem = [0] * 64
        self.ctrl_en = 0
        self.irq_flags = self.irq_en = 0
        self.owner = 0
        self.od = 0
        self.sync_bypass = 0
        self.sync1 = self.sync2 = 0
        self.pad_out = self.pad_oe = 0
        self._bus = None
        self.cycle = 0

    @property
    def op_hist(self):
        return [sum(e.op_hist[i] for e in self.engines) for i in range(8)]

    # ---- host access ---------------------------------------------------------
    def write(self, addr, data):
        """Queue a bus write for the next clock() call."""
        self._bus = ("w", addr & 0xFF, data & M16)

    def read_req(self, addr):
        """Queue a bus read; the value is returned by the next clock()."""
        self._bus = ("r", addr & 0xFF, 0)

    def read_value(self, addr):
        """Combinational read (no side effects except none): mirrors bus_rdata."""
        a = addr & 0xFF
        if a < 0x10:
            e = self.engines
            if a == 0: return 0x5045
            if a == 1: return 0x0100
            if a == 2: return self.ctrl_en
            if a == 3:
                v = 0
                for i, en in enumerate(e):
                    v |= (len(en.txf) == 4) << i
                    v |= (len(en.txf) == 0) << (4 + i)
                    v |= (len(en.rxf) == 4) << (8 + i)
                    v |= (len(en.rxf) == 0) << (12 + i)
                return v
            if a == 4: return self.irq_flags
            if a == 5: return self.irq_en
            if a == 6: return self.owner & M16
            if a == 7: return (self.owner >> 16) & M16
            if a == 8: return (self.owner >> 32) & 0x3F
            if a == 9: return self.od
            if a == 10: return self.sync_bypass & M16
            if a == 11: return (self.sync_bypass >> 16) & 7
            if a == 12: return self.gpio_val() & M16
            if a == 13: return (self.gpio_val() >> 16) & 7
            return 0
        if 0x40 <= a < 0x80:
            en = self.engines[(a >> 4) & 3]
            c, r = en.cfg, a & 15
            vals = {0: en.rxf[0] if en.rxf else 0, 1: c.clkdiv_int, 2: c.clkdiv_frac,
                    3: c.execctrl, 4: c.shiftctrl, 5: c.pinctrl, 6: c.pinctrl2,
                    7: c.progbase, 8: en.pc, 9: c.toolcfg, 10: c.crc_poly, 11: c.crc_init,
                    12: c.match_val, 13: c.match_mask, 14: c.edgectrl}
            if r == 15:
                t = en.tflags()
                fl = sum(t[i] << i for i in range(5))
                return (len(en.txf) | (len(en.rxf) << 4) | (fl << 8) |
                        (en.crc_en << 13) | (en.stuff_en << 14) | (en.line_en << 15))
            return vals[r]
        if 0x80 <= a < 0xC0:
            return self.imem[a & 63]
        return 0

    # ---- GPIO helpers --------------------------------------------------------
    def gpio_val(self):
        """GPIO values seen by engines: synchronised inputs, outputs 8..13."""
        sync = (self.sync_bypass & self.sync1) | (~self.sync_bypass & self.sync2)
        return (sync & 0x7C0FF) | (self.pad_out & 0x03F00)

    def combine_outputs(self):
        """GPIO output combiner (mirrors the always @* block in pemu_core.v)."""
        out = oe = 0
        for p in range(19):
            own = (self.owner >> (2 * p)) & 3
            en = self.engines[own]
            off = (p - en.cfg.winbase) & 31
            o = (en.pins_out >> off) & 1 if off < 8 else 0
            e = (en.pins_oe >> off) & 1 if off < 8 else 0
            if p < 8 and (self.od >> p) & 1:
                e, o = e & (o ^ 1), 0
            out |= o << p
            oe |= e << p
        self.pad_out, self.pad_oe = out, oe

    # ---- one clock -----------------------------------------------------------
    def clock(self, pads_in=0):
        """Advance one clock. pads_in = raw GPIO 0..18 pad inputs.

        Returns the value read if a read was queued, else None.
        """
        bus, self._bus = self._bus, None
        we = bus is not None and bus[0] == "w"
        re = bus is not None and bus[0] == "r"
        addr = bus[1] if bus else 0
        data = bus[2] if bus else 0
        rdata = self.read_value(addr) if re else None

        ctrl_wr = we and addr == 0x02
        restart = (data >> 4) & 15 if ctrl_wr else 0
        div_restart = (data >> 8) & 15 if ctrl_wr else 0
        flush = (data >> 12) & 15 if ctrl_wr else 0

        gpio_all = self.gpio_val()
        all_set = all_clr = 0
        results = []
        for i, en in enumerate(self.engines):
            wb = en.cfg.winbase
            win = 0
            for w in range(8):
                win |= ((gpio_all >> ((wb + w) & 31)) & 1) << w
            hit = 0x40 <= addr < 0x80 and ((addr >> 4) & 3) == i
            force = data if (we and hit and (addr & 15) == 8) else None
            fa, s, cl, pop, push = en.step((self.ctrl_en >> i) & 1, (restart >> i) & 1,
                                           self.imem, win, gpio_all, self.irq_flags, force)
            all_set |= s
            all_clr |= cl
            host_push = data if (we and hit and (addr & 15) == 0) else None
            host_pop = re and hit and (addr & 15) == 0
            results.append((host_push, host_pop, pop, push))

        # ---- clock edge: engines -------------------------------------------
        for i, en in enumerate(self.engines):
            host_push, host_pop, pop, push = results[i]
            en.commit((div_restart >> i) & 1, (flush >> i) & 1, host_push, host_pop, pop, push)

        # ---- clock edge: global registers --------------------------------------
        host_clr = data & 0xFF if (we and addr == 4) else 0
        host_set = (data >> 8) & 0xFF if (we and addr == 4) else 0
        self.irq_flags = (self.irq_flags & ~(all_clr | host_clr) & 0xFF) | all_set | host_set
        if we:
            if addr == 0x02: self.ctrl_en = data & 15
            elif addr == 0x05: self.irq_en = data & 0xFF
            elif addr == 0x06: self.owner = (self.owner & ~0xFFFF) | data
            elif addr == 0x07: self.owner = (self.owner & ~(0xFFFF << 16)) | (data << 16)
            elif addr == 0x08: self.owner = (self.owner & 0xFFFFFFFF) | ((data & 0x3F) << 32)
            elif addr == 0x09: self.od = data & 0xFF
            elif addr == 0x0A: self.sync_bypass = (self.sync_bypass & ~0xFFFF) | data
            elif addr == 0x0B: self.sync_bypass = (self.sync_bypass & 0xFFFF) | ((data & 7) << 16)
            elif 0x40 <= addr < 0x80:
                c = self.engines[(addr >> 4) & 3].cfg
                r = addr & 15
                field = {1: "clkdiv_int", 3: "execctrl", 4: "shiftctrl", 5: "pinctrl",
                         7: "progbase", 9: "toolcfg", 10: "crc_poly", 11: "crc_init",
                         12: "match_val", 13: "match_mask"}
                if r in field:
                    setattr(c, field[r], data & (0x3F if r == 7 else M16))
                elif r == 2: c.clkdiv_frac = data & 0xFF
                elif r == 6: c.pinctrl2 = data & 0x3FFF
                elif r == 14: c.edgectrl = data & 3
            elif 0x80 <= addr < 0xC0:
                self.imem[addr & 63] = data

        # ---- clock edge: GPIO synchronisers, then the output combiner ---------------
        self.sync2, self.sync1 = self.sync1, pads_in & 0x7FFFF
        self.combine_outputs()
        self.cycle += 1
        return rdata
