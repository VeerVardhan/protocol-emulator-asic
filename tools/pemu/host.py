"""
host.py -- drive the golden model the way the RP2350 host drives the chip.

WHY
    Protocol programs are developed and tested against the model first: it
    runs about 1000x faster than RTL simulation and shows the same cycles.
    ModelHost gives the model the host's view (register writes, FIFO traffic,
    program loading), and run() connects GPIO pads to peer devices (UART
    receivers, SPI peripherals, I2C targets) written independently of PEMU.

    Every register access costs one clock here; the real SPI link is slower,
    which only adds idle time, never changes what the engines do.
"""
from .asm import Program
from .model import Chip

ENGINE_REGS = {"fifo": 0, "clkdiv_int": 1, "clkdiv_frac": 2, "execctrl": 3, "shiftctrl": 4,
               "pinctrl": 5, "pinctrl2": 6, "progbase": 7, "instr": 8, "toolcfg": 9,
               "crc_poly": 10, "crc_init": 11, "match_val": 12, "match_mask": 13,
               "edgectrl": 14, "tstat": 15}


def shiftctrl(autopush=0, autopull=0, in_right=0, out_right=0, push_thresh=16,
              pull_thresh=16, status_n=0):
    """Build a SHIFTCTRL value from named fields (thresholds 1..16)."""
    return (autopush | (autopull << 1) | (in_right << 2) | (out_right << 3) |
            ((push_thresh & 15) << 4) | ((pull_thresh & 15) << 8) | (status_n << 12))


def pinctrl(out_base=0, out_count=0, set_base=0, set_count=0, sideset_base=0):
    return out_base | (out_count << 3) | (set_base << 7) | (set_count << 10) | (sideset_base << 13)


def pinctrl2(in_base=0, jmp_pin=0, winbase=0, sideset_count=0):
    return sideset_count | (in_base << 3) | (jmp_pin << 6) | (winbase << 9)


def clkdiv(ratio):
    """CLKDIV_INT and CLKDIV_FRAC for a divider ratio such as 31.25."""
    i = int(ratio)
    return i, int(round((ratio - i) * 256)) & 0xFF


class ModelHost:
    def __init__(self, chip=None, pads=None):
        self.chip = chip or Chip()
        self.pads_fn = pads          # f(chip) -> pads_in for this clock, or None
        self.pads_in = 0

    # ---- one clock with an optional bus access ------------------------------
    def tick(self, write=None, read=None):
        if write is not None:
            self.chip.write(*write)
        elif read is not None:
            self.chip.read_req(read)
        if self.pads_fn:
            self.pads_in = self.pads_fn(self.chip)
        return self.chip.clock(self.pads_in)

    def write(self, addr, *words, fixed=False):
        for i, w in enumerate(words):
            self.tick(write=(addr if fixed else addr + i, w))

    def read(self, addr):
        return self.tick(read=addr)

    def reg(self, engine, name):
        return 0x40 + 16 * engine + ENGINE_REGS[name]

    def run(self, clocks):
        for _ in range(clocks):
            self.tick()

    def run_until(self, cond, limit=1_000_000):
        for n in range(limit):
            if cond():
                return n
            self.tick()
        raise TimeoutError("condition not reached")

    # ---- program loading ---------------------------------------------------------
    def load(self, engine, prog: Program, progbase=0, jmp_sel=0, status_sel=0, **cfg):
        """Write the program to instruction memory and configure the engine.

        cfg: register values by name (see ENGINE_REGS); EXECCTRL and the
        side-set count come from the program.
        """
        self.write(0x80 + progbase, *prog.words)
        cfg["execctrl"] = prog.execctrl(jmp_sel, status_sel)
        cfg["pinctrl2"] = (cfg.get("pinctrl2", 0) & ~7) | prog.sideset_count
        cfg["progbase"] = progbase
        for name, val in cfg.items():
            self.write(self.reg(engine, name), val)

    def force(self, engine, *instrs):
        """Execute instructions on a disabled engine (one per clock)."""
        for w in instrs:
            self.write(self.reg(engine, "instr"), w)
            self.tick()

    def owners(self, mapping):
        """mapping: {gpio: engine}; other GPIOs keep engine 0."""
        v = 0
        for g, e in mapping.items():
            v |= e << (2 * g)
        self.write(0x06, v & 0xFFFF, (v >> 16) & 0xFFFF, (v >> 32) & 0x3F)

    def enable(self, mask, restart=0):
        self.write(0x02, mask | (restart << 4))

    def push(self, engine, *words):
        self.write(self.reg(engine, "fifo"), *words, fixed=True)

    def rx_level(self, engine):
        return len(self.chip.engines[engine].rxf)

    def pop(self, engine):
        return self.read(self.reg(engine, "fifo"))
