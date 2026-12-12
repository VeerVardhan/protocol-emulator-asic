"""
pemu_host.py -- host-side helpers for the top-level cocotb tests.

WHAT IS HERE
    SpiHost  : bit-bangs the PEMU SPI protocol (docs/registers.md section 2) on
               ui_in[0..2] / uo_out[0], exactly as the RP2350 on the demo board
               will, so these tests exercise the real host path.
    load()   : writes an assembled program into instruction memory and the
               engine registers that the program needs (wrap, side-set).
"""
from cocotb.triggers import ClockCycles, FallingEdge

SCK, CSN, MOSI = 0, 1, 2          # ui_in bit positions


class SpiHost:
    def __init__(self, dut, half_period=5):
        # half_period is in chip clocks; the spec allows SCK up to clk/8.
        self.dut = dut
        self.half = half_period
        self.ui = 0b010           # CS_n high, SCK low

    def _set(self, bit, val):
        self.ui = (self.ui & ~(1 << bit)) | (val << bit)
        self.dut.ui_in.value = self.ui | (self.dut_gpio_inputs() << 3)

    def dut_gpio_inputs(self):
        """GPIO 14..18 pad values that tests may want to drive (ui_in[7:3])."""
        return getattr(self, "gpio_in", 0) & 0x1F

    def set_gpio_in(self, v):
        """Drive GPIO 14..18 (ui_in[7:3]) without disturbing the SPI pins."""
        self.gpio_in = v & 0x1F
        self.dut.ui_in.value = self.ui | (self.gpio_in << 3)

    async def _xfer_bit(self, out_bit):
        """One SPI bit, mode 0: set MOSI, raise SCK (sample), lower SCK."""
        self._set(MOSI, out_bit)
        await ClockCycles(self.dut.clk, self.half)
        self._set(SCK, 1)
        await ClockCycles(self.dut.clk, self.half)
        in_bit = int(self.dut.uo_out.value) & 1
        self._set(SCK, 0)
        return in_bit

    async def _xfer(self, value, nbits):
        r = 0
        for i in range(nbits - 1, -1, -1):
            r = (r << 1) | await self._xfer_bit((value >> i) & 1)
        return r

    async def transaction(self, write, addr, words=(), nread=0, fixed=False):
        await FallingEdge(self.dut.clk)
        self._set(CSN, 0)
        await ClockCycles(self.dut.clk, self.half)
        await self._xfer((write << 7) | (fixed << 6), 8)
        await self._xfer(addr, 8)
        out = []
        if write:
            for w in words:
                await self._xfer(w, 16)
        else:
            for _ in range(nread):
                out.append(await self._xfer(0, 16))
        await ClockCycles(self.dut.clk, self.half)
        self._set(CSN, 1)
        await ClockCycles(self.dut.clk, 2 * self.half)
        return out

    async def write(self, addr, *words, fixed=False):
        await self.transaction(1, addr, words, fixed=fixed)

    async def read(self, addr, n=1, fixed=False):
        return await self.transaction(0, addr, nread=n, fixed=fixed)


async def load(spi, engine, prog, progbase=0, **cfg):
    """Load an assembled Program into engine `engine`.

    cfg keys are register names from docs/registers.md (lower case), e.g.
    clkdiv_int=4, shiftctrl=..., pinctrl=..., pinctrl2=...; EXECCTRL and the
    side-set fields of PINCTRL2 are filled in from the program unless given.
    """
    await spi.write(0x80 + progbase, *prog.words)
    base = 0x40 + 16 * engine
    regs = {"clkdiv_int": 1, "clkdiv_frac": 2, "execctrl": 3, "shiftctrl": 4,
            "pinctrl": 5, "pinctrl2": 6, "progbase": 7, "toolcfg": 9, "crc_poly": 10,
            "crc_init": 11, "match_val": 12, "match_mask": 13, "edgectrl": 14}
    cfg.setdefault("execctrl", prog.execctrl(cfg.pop("jmp_sel", 0)))
    cfg["pinctrl2"] = (cfg.get("pinctrl2", 0) & ~7) | prog.sideset_count
    cfg["progbase"] = progbase
    for name, val in cfg.items():
        await spi.write(base + regs[name], val)


class ChipHost:
    """Same API as tools/pemu/host.py ModelHost, over the real SPI link, so
    the host procedures of the model tests carry over to the RTL unchanged."""

    REGS = {"fifo": 0, "clkdiv_int": 1, "clkdiv_frac": 2, "execctrl": 3, "shiftctrl": 4,
            "pinctrl": 5, "pinctrl2": 6, "progbase": 7, "instr": 8, "toolcfg": 9,
            "crc_poly": 10, "crc_init": 11, "match_val": 12, "match_mask": 13,
            "edgectrl": 14, "tstat": 15}

    def __init__(self, spi):
        self.spi = spi

    def reg(self, engine, name):
        return 0x40 + 16 * engine + self.REGS[name]

    async def load(self, engine, prog, progbase=0, jmp_sel=0, **cfg):
        await self.spi.write(0x80 + progbase, *prog.words)
        cfg["execctrl"] = prog.execctrl(jmp_sel)
        cfg["pinctrl2"] = (cfg.get("pinctrl2", 0) & ~7) | prog.sideset_count
        cfg["progbase"] = progbase
        for name, val in cfg.items():
            await self.spi.write(self.reg(engine, name), val)

    async def force(self, engine, *instrs):
        for w in instrs:
            await self.spi.write(self.reg(engine, "instr"), w)

    async def enable(self, mask, restart=0):
        await self.spi.write(0x02, mask | (restart << 4))

    async def tstat(self, engine):
        (v,) = await self.spi.read(self.reg(engine, "tstat"))
        return v & 7, (v >> 4) & 7          # TX level, RX level

    async def push(self, engine, word):
        """Push one word once the TX FIFO has space."""
        while (await self.tstat(engine))[0] >= 4:
            pass
        await self.spi.write(self.reg(engine, "fifo"), word, fixed=True)

    async def pop_all(self, engine):
        out = []
        while True:
            _, rx = await self.tstat(engine)
            if rx == 0:
                return out
            out += await self.spi.read(self.reg(engine, "fifo"), rx, fixed=True)
