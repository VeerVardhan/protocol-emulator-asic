"""
test_demos.py -- the protocol demos (CAN, USB low speed) replayed on the RTL
in lockstep with the golden model.

WHAT IT DOES
    1. Runs a demo bench from tools/tests/test_link_toolkit.py on the model
       and records, per clock, the host's bus access and the GPIO inputs.
    2. Replays that trace on src/pemu_core.v and on a fresh model, comparing
       the full state of all engines, the pads and every read value on every
       clock.

WHY
    The random lockstep test (test_lockstep.py) covers the ISA broadly; this
    one proves that the real demo programs, with their exact timing, FIFO
    traffic and loopback wiring, behave identically in RTL. Together with the
    model-level tests against the textbook encoders, this closes the loop
    "reference == model == RTL" for the toolkit protocols.
"""
import os
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge

HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, "..", "..", "tools"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "tools", "tests"))
from pemu.model import Chip  # noqa: E402
import test_link_toolkit as demo  # noqa: E402
from test_lockstep import compare  # noqa: E402


def record_trace(make_bench, setup, tx_words, rx_words, enable, clocks):
    """Run a demo on the model and return [(write, read, pads_in), ...]."""
    b = make_bench()
    trace = []
    orig = b.h.tick

    def tick(write=None, read=None):          # wraps every model clock
        r = orig(write=write, read=read)
        trace.append((write, read, b.h.pads_in))
        return r
    b.h.tick = tick
    setup(b)
    b.tx_queue[0], b.tx_queue[2] = list(tx_words), list(rx_words)
    b.h.enable(enable, restart=enable)
    b.service(clocks)
    return trace, b


async def replay(dut, trace):
    """Drive the trace into the RTL, clock a fresh model alongside, compare."""
    chip = Chip()
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    dut.rst.value = 1
    for sig in (dut.bus_we, dut.bus_re, dut.bus_addr, dut.bus_wdata, dut.gpio_pad_in):
        sig.value = 0
    for _ in range(3):
        await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.rst.value = 0

    async def clock(write=None, read=None, pads=0, check=True, expect=None):
        dut.bus_we.value = 1 if write else 0
        dut.bus_re.value = 1 if read is not None else 0
        dut.bus_addr.value = write[0] if write else (read or 0)
        dut.bus_wdata.value = write[1] if write else 0
        dut.gpio_pad_in.value = pads
        if write:
            chip.write(*write)
        elif read is not None:
            chip.read_req(read)
        await ReadOnly()
        if expect is not None:                 # read data of the previous clock
            assert int(dut.bus_rdata.value) == expect, "read data differs"
        await RisingEdge(dut.clk)
        got = chip.clock(pads)
        await FallingEdge(dut.clk)
        if check:
            compare(dut, chip, n)
        return got

    # Instruction memory has no reset: clear it on both sides first.
    n = 0
    for a in range(64):
        await clock(write=(0x80 + a, 0), check=False)
    checking, expect = False, None
    for n, (write, read, pads) in enumerate(trace):
        checking = checking or (write is not None and write[0] == 0x02)   # after ENABLE
        value = await clock(write, read, pads, check=checking, expect=expect)
        expect = value if read is not None else None
    dut._log.info(f"{len(trace)} clocks replayed in lockstep")


@cocotb.test()
async def can_loopback(dut):
    ident, data = 0x000, [0x00, 0xFF, 0x00]
    frame = demo.ref.can_frame_bits(ident, data)
    _, m = demo.can_rx_expected(frame)
    trace, b = record_trace(lambda: demo.Bench(loop=True), demo.setup_can,
                            [len(frame) - 1] + demo.ref.pack_msb(frame), [m - 1],
                            0b101, demo.CPB * (len(frame) + 60))
    assert b.rx[2] == demo.can_rx_expected(frame)[0], "trace must hold a complete good frame"
    await replay(dut, trace)


@cocotb.test()
async def usb_ls_loopback(dut):
    pid, data = 0xB, [0xFF, 0xFF, 0x7F, 0x00, 0xFE]
    _, m = demo.usb_rx_expected(pid, data)
    trace, b = record_trace(lambda: demo.Bench(loop=True), demo.setup_usb,
                            demo.usb_tx_words(pid, data), [m - 1],
                            0b101, demo.CPB * (len(data) * 8 + 80))
    assert b.rx[2] == demo.usb_rx_expected(pid, data)[0], "trace must hold a complete good packet"
    await replay(dut, trace)
