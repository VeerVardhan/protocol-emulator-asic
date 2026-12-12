"""
test_lockstep.py -- RTL (src/pemu_core.v) vs golden model (tools/pemu/model.py),
compared on every clock.

WHAT IT DOES
    Each test loads random instruction memory and random engine configuration
    through the register bus, then runs thousands of clocks with random host
    traffic (FIFO writes/reads, IRQ writes, forced instructions, restarts) and
    random GPIO inputs. After every clock it compares the full architectural
    state of all four engines, the GPIO pads, the IRQ flags and any read data.
    The first difference stops the test and prints both sides, which is how
    spec, RTL and model are kept identical.

WHY RANDOM PROGRAMS
    Random 16-bit words exercise every opcode, operand and corner (stalls,
    EXEC, PC redirects, side-set, toolkit) far more densely than hand-written
    protocol programs, which are covered by the protocol tests instead.
"""
import os
import random
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, RisingEdge, ReadOnly

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "tools"))
from pemu.model import Chip  # noqa: E402

# RTL register name -> model attribute, for the per-engine comparison.
SIGNALS = {
    "pc": "pc", "ir": "ir", "refetch": "refetch", "x": "x", "y": "y", "isr": "isr",
    "osr": "osr", "isr_cnt": "isr_cnt", "osr_cnt": "osr_cnt", "delay_cnt": "delay",
    "exec_pend": "exec_pend", "exec_reg": "exec_reg", "irq_hold": "irq_hold",
    "div_cnt": "div_cnt", "div_acc": "div_acc", "crc": "crc", "crc_en": "crc_en",
    "stuff_en": "stuff_en", "line_en": "line_en", "run": "run", "last_bit": "last",
    "stuff_err": "err", "line_st": "line", "edge_ctr": "edge_ctr", "stamp": "stamp",
    "edge_flag": "edge_flag", "edge_prev": "edge_prev", "pins_out": "pins_out",
    "pins_oe": "pins_oe", "tx_lvl": "tx_lvl", "rx_lvl": "rx_lvl", "tick_ge": "tick_ge",
}


def engine_handle(dut, i):
    return dut.eng[i].u_engine


def compare(dut, chip, cyc):
    """Compare every engine's state and the pads; raise on the first mismatch."""
    for i, en in enumerate(chip.engines):
        h = engine_handle(dut, i)
        snap = en.snapshot()
        for sig, attr in SIGNALS.items():
            rtl = int(getattr(h, sig).value)
            if rtl != snap[attr]:
                raise AssertionError(
                    f"cycle {cyc}: engine {i} {sig}: RTL {rtl:#x} model {snap[attr]:#x}\n"
                    f"model state: {snap}")
    pads = (int(dut.gpio_pad_out.value), int(dut.gpio_pad_oe.value))
    if pads != (chip.pad_out, chip.pad_oe):
        raise AssertionError(f"cycle {cyc}: pads RTL {pads} model {(chip.pad_out, chip.pad_oe)}")
    if int(dut.irq_flags.value) != chip.irq_flags:
        raise AssertionError(f"cycle {cyc}: irq RTL {int(dut.irq_flags.value):#x} model {chip.irq_flags:#x}")


def random_config(rng, e):
    """Random but sensible configuration writes for engine e: (addr, data)."""
    base = 0x40 + 16 * e
    return [
        (base + 0x1, rng.choice([1, 1, 1, 2, 3])),                 # CLKDIV_INT
        (base + 0x2, rng.choice([0, 0, 0x40, 0x80, rng.randrange(256)])),
        (base + 0x3, rng.randrange(1 << 16)),                       # EXECCTRL
        (base + 0x4, rng.randrange(1 << 15)),                       # SHIFTCTRL
        (base + 0x5, rng.randrange(1 << 16)),                       # PINCTRL
        (base + 0x6, rng.randrange(1 << 14)),                       # PINCTRL2
        (base + 0x7, rng.randrange(64)),                            # PROGBASE
        (base + 0x9, rng.randrange(1 << 16)),                       # TOOLCFG
        (base + 0xA, rng.randrange(1 << 16)),                       # CRC_POLY
        (base + 0xB, rng.randrange(1 << 16)),                       # CRC_INIT
        (base + 0xC, rng.randrange(1 << 16)),                       # MATCH_VAL
        (base + 0xD, rng.choice([0, 0xFF, rng.randrange(1 << 16)])),
        (base + 0xE, rng.randrange(4)),                             # EDGECTRL
    ]


def random_program_word(rng):
    """Random instruction, biased toward small delays so programs move."""
    w = rng.randrange(1 << 16)
    if rng.random() < 0.7:
        w &= ~(0x1F << 8)
    return w


async def run_lockstep(dut, seed, cycles):
    rng = random.Random(seed)
    chip = Chip()
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())

    # ---- reset -----------------------------------------------------------
    dut.rst.value = 1
    dut.bus_we.value = 0
    dut.bus_re.value = 0
    dut.bus_addr.value = 0
    dut.bus_wdata.value = 0
    dut.gpio_pad_in.value = 0
    for _ in range(3):
        await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.rst.value = 0

    pads = 0
    cyc = 0
    prev_read = None

    async def one_clock(we=0, re=0, addr=0, data=0, pads_in=0, check=True):
        """Drive one bus access + pads, clock RTL and model, compare."""
        nonlocal cyc, prev_read
        dut.bus_we.value = we
        dut.bus_re.value = re
        dut.bus_addr.value = addr
        dut.bus_wdata.value = data
        dut.gpio_pad_in.value = pads_in
        if we:
            chip.write(addr, data)
        elif re:
            chip.read_req(addr)
        await ReadOnly()
        # bus_rdata is registered: in this clock it shows the register that was
        # addressed in the previous clock, with the state of that clock.
        compare_read = check and prev_read is not None and (prev_read[0] or rng.random() < 0.1)
        rtl_rdata = int(dut.bus_rdata.value) if compare_read else 0
        if compare_read:
            assert rtl_rdata == prev_read[2], \
                f"cycle {cyc}: read {prev_read[1]:#x} RTL {rtl_rdata:#x} model {prev_read[2]:#x}"
        prev_read = (re, addr, chip.read_value(addr))
        await RisingEdge(dut.clk)
        chip.clock(pads_in)
        await FallingEdge(dut.clk)
        cyc += 1
        if check:
            compare(dut, chip, cyc)

    # ---- load instruction memory and configuration (engines disabled) ------
    for a in range(64):
        await one_clock(we=1, addr=0x80 + a, data=random_program_word(rng), check=False)
    for e in range(4):
        for addr, data in random_config(rng, e):
            await one_clock(we=1, addr=addr, data=data, check=False)
    for addr in (0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x05):
        await one_clock(we=1, addr=addr, data=rng.randrange(1 << 16), check=False)
    # Restart all engines (fetches local address 0), then let ir settle.
    await one_clock(we=1, addr=0x02, data=0x00F0, check=False)
    await one_clock(check=True)

    # ---- run with random host traffic ---------------------------------------
    await one_clock(we=1, addr=0x02, data=rng.choice([0x0F, 0x0F, 0x05, 0x03]))
    for _ in range(cycles):
        if rng.random() < 0.3:
            pads = rng.randrange(1 << 19)
        r = rng.random()
        e = rng.randrange(4)
        if r < 0.10:
            await one_clock(we=1, addr=0x40 + 16 * e, data=rng.randrange(1 << 16), pads_in=pads)
        elif r < 0.20:
            await one_clock(re=1, addr=0x40 + 16 * e, pads_in=pads)
        elif r < 0.22:
            await one_clock(we=1, addr=0x04, data=rng.randrange(1 << 16), pads_in=pads)
        elif r < 0.225:
            await one_clock(we=1, addr=0x48 + 16 * e, data=random_program_word(rng), pads_in=pads)
        elif r < 0.227:
            await one_clock(we=1, addr=0x02, data=0x000F | (rng.randrange(16) << 4)
                            | (rng.randrange(16) << 8) | (rng.randrange(4) << 12), pads_in=pads)
        elif r < 0.25:
            await one_clock(re=1, addr=rng.randrange(0xC0), pads_in=pads)
        else:
            await one_clock(pads_in=pads)
    # ---- coverage summary: how much did the engines actually do? ----------
    dut._log.info(f"seed {seed}: {cyc} clocks compared; executed per engine: "
                  f"{[en.stats_exec for en in chip.engines]}; opcode histogram {chip.op_hist}")


@cocotb.test()
async def lockstep_seed1(dut):
    await run_lockstep(dut, seed=int(os.environ.get("SEED", "1")), cycles=int(os.environ.get("CYCLES", "3000")))
