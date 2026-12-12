"""
test.py -- top-level tests of tt_um_veervardhan_pemu through the real SPI link.

These run in the template's GitHub Action (RTL) and again on the gate-level
netlist (GATES=yes), so they are the end-to-end proof that the chip works:
    test_id_and_memory : SPI framing, register map, instruction memory
    test_uart_tx       : the unmodified pico-examples uart_tx program, checked
                         by an independent UART receiver written here
    test_spi_controller: pico-examples spi_cpha0 against an SPI peripheral model
    test_i2c           : PEMU's open-drain i2c program against an I2C target model
The peers (tools/pemu/peers.py) are stepped once per chip clock.
"""
import os
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
from pemu.asm import assemble, assemble_file  # noqa: E402
from pemu.host import pinctrl, pinctrl2, shiftctrl  # noqa: E402
from pemu.peers import I2cTarget, SpiPeripheral  # noqa: E402
from pemu_host import ChipHost, SpiHost, load  # noqa: E402
from cocotb.triggers import FallingEdge  # noqa: E402

PROGS = os.path.join(os.path.dirname(__file__), "..", "programs")


def prog(name):
    return assemble_file(os.path.join(PROGS, name + ".pasm"))

CLK_NS = 20                     # 50 MHz, the default TT clock period of this design


async def reset(dut):
    cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())
    dut.ena.value = 1
    dut.ui_in.value = 0b010     # CS_n high
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    return SpiHost(dut)


@cocotb.test()
async def test_id_and_memory(dut):
    spi = await reset(dut)
    # ID and VERSION registers, read in one burst (address auto-increments).
    ident, version = await spi.read(0x00, 2)
    assert ident == 0x5045, f"ID {ident:#x}"
    assert version == 0x0100, f"VERSION {version:#x}"
    # Instruction memory: burst write then burst read back.
    words = [(0x1234 * (i + 1)) & 0xFFFF for i in range(8)]
    await spi.write(0x80 + 10, *words)
    back = await spi.read(0x80 + 10, len(words))
    assert back == words, f"imem readback {back} != {words}"


UART_TX = """
.program uart_tx
.side_set 1 opt
; An 8n1 UART transmit program with 8 execution cycles per symbol
    pull       side 1 [7]  ; Assert stop bit, or stall with line in idle state
    set x, 7   side 0 [7]  ; Preload bit counter, assert start bit for 8 clocks
bitloop:                   ; This loop will run 8 times (8n1 UART)
    out pins, 1            ; Shift 1 bit from OSR to the first OUT pin
    jmp x-- bitloop   [6]  ; Each loop iteration is 8 cycles.
"""


async def uart_receive(dut, bit, clocks_per_bit, nbytes, timeout=200000):
    """Independent UART receiver: watch uo_out[bit], sample mid-bit."""
    got = []
    waited = 0
    # The line is low until the program drives its idle (high) level.
    while not (int(dut.uo_out.value) >> bit) & 1:
        await ClockCycles(dut.clk, 1)
        waited += 1
        assert waited < timeout, "UART line never went idle"
    while len(got) < nbytes:
        # wait for the start bit (falling edge to 0)
        while (int(dut.uo_out.value) >> bit) & 1:
            await ClockCycles(dut.clk, 1)
            waited += 1
            assert waited < timeout, f"UART timeout, received {got}"
        await ClockCycles(dut.clk, clocks_per_bit // 2)
        assert ((int(dut.uo_out.value) >> bit) & 1) == 0, "glitch instead of a start bit"
        v = 0
        for i in range(8):
            await ClockCycles(dut.clk, clocks_per_bit)
            v |= ((int(dut.uo_out.value) >> bit) & 1) << i
        await ClockCycles(dut.clk, clocks_per_bit)
        assert (int(dut.uo_out.value) >> bit) & 1, "missing stop bit"
        got.append(v)
    return got


@cocotb.test()
async def test_uart_tx(dut):
    spi = await reset(dut)
    prog = assemble(UART_TX)
    # Engine 0 drives GPIO 8 (uo_out[2]): window base 8, OUT and side-set on
    # window pin 0. OUT shifts right (LSB first). Divider 4: 32 clocks per bit.
    await load(spi, 0, prog, progbase=0,
               clkdiv_int=4,
               shiftctrl=(1 << 3),                       # OUT_SHIFTDIR = right
               pinctrl=(1 << 3),                         # OUT_BASE 0, OUT_COUNT 1, SIDESET_BASE 0
               pinctrl2=(8 << 9))                        # WINBASE = GPIO 8
    await spi.write(0x06, 0, 0, 0)                       # OWNER: all GPIOs -> engine 0
    await spi.write(0x40, 0x55, 0xA3, 0x0F, fixed=True)  # three bytes into the TX FIFO (fixed address)
    rx = cocotb.start_soon(uart_receive(dut, 2, 32, 3))
    await spi.write(0x02, 0x0011)                        # restart + enable engine 0
    got = await rx
    assert got == [0x55, 0xA3, 0x0F], f"received {[hex(b) for b in got]}"


async def run_peer(dut, spi, fn):
    """Call fn() once per clock (at the falling edge) forever."""
    while True:
        await FallingEdge(dut.clk)
        fn()


@cocotb.test()
async def test_spi_controller(dut):
    spi = await reset(dut)
    host = ChipHost(spi)
    reply = [0x9A, 0x00, 0xFF, 0x5C]
    periph = SpiPeripheral(reply)

    def step():
        uo = int(dut.uo_out.value)
        miso = periph.step((uo >> 2) & 1, (uo >> 3) & 1)       # SCK = GPIO 8, MOSI = GPIO 9
        spi.set_gpio_in(miso)                                  # MISO = GPIO 14 = ui_in[3]

    cocotb.start_soon(run_peer(dut, spi, step))
    await host.load(0, prog("spi_cpha0"), clkdiv_int=2,
                    shiftctrl=shiftctrl(autopush=1, autopull=1, push_thresh=8, pull_thresh=8),
                    pinctrl=pinctrl(out_base=1, out_count=1, sideset_base=0),
                    pinctrl2=pinctrl2(in_base=6, winbase=8))
    await host.enable(1, restart=1)
    sent = [0x3C, 0xA5, 0x00, 0xFF]
    got = []
    for b in sent:
        await host.push(0, b << 8)
        got += [w & 0xFF for w in await host.pop_all(0)]
    await ClockCycles(dut.clk, 400)
    got += [w & 0xFF for w in await host.pop_all(0)]
    assert periph.received == sent, f"peripheral got {periph.received}"
    assert got == reply, f"controller got {got}"


@cocotb.test()
async def test_i2c(dut):
    spi = await reset(dut)
    host = ChipHost(spi)
    target = I2cTarget(0x50, read_data=[0xDE, 0xAD])
    drive = {"t": 1}

    def step():
        oe, out = int(dut.uio_oe.value), int(dut.uio_out.value)
        sda_chip = 0 if (oe & 1) and not (out & 1) else 1          # open drain: only pulls low
        scl = 0 if (oe & 2) and not (out & 2) else 1
        sda = sda_chip & drive["t"]
        drive["t"] = target.step(scl, sda)
        dut.uio_in.value = (sda_chip & drive["t"]) | (scl << 1)

    cocotb.start_soon(run_peer(dut, spi, step))
    p = prog("i2c")
    sc0sd0, sc0sd1, sc1sd0, sc1sd1 = prog("i2c_ctrl").words
    await host.load(0, p, clkdiv_int=2,
                    shiftctrl=shiftctrl(autopush=1, autopull=1, push_thresh=8, pull_thresh=16),
                    pinctrl=pinctrl(out_base=0, out_count=1, set_base=0, set_count=2, sideset_base=1),
                    pinctrl2=pinctrl2(in_base=0, jmp_pin=0, winbase=0))
    await spi.write(0x09, 0b11)                                   # GPIO 0, 1 open-drain
    await host.force(0, 0xE003, 0xE083, p.labels["entry_point"])  # set pins 3; set pindirs 3; jmp entry
    await spi.write(host.reg(0, "pinctrl"),
                    pinctrl(out_base=0, out_count=1, set_base=0, set_count=1, sideset_base=1))
    await host.enable(1)
    start, stop = [1 << 10, sc1sd0, sc0sd0], [2 << 10, sc0sd0, sc1sd0, sc1sd1]
    # Write two bytes to 0x50.
    for w in start + [(0x50 << 2) | 1, (0x12 << 1) | 1, (0x34 << 1) | (1 << 9) | 1] + stop:
        await host.push(0, w)
        await host.pop_all(0)
    await ClockCycles(dut.clk, 3000)
    await host.pop_all(0)
    assert target.transactions and target.transactions[-1] == ("w", [0x12, 0x34]), target.transactions
    # Read two bytes from 0x50.
    rx = []
    for w in start + [(((0x50 << 1) | 1) << 1) | 1, (0xFF << 1), (0xFF << 1) | (1 << 9) | 1] + stop:
        await host.push(0, w)
        rx += await host.pop_all(0)
    await ClockCycles(dut.clk, 3000)
    rx += await host.pop_all(0)
    assert [w & 0xFF for w in rx][1:] == [0xDE, 0xAD], f"read {rx}"
    (irq,) = await spi.read(0x04)
    assert irq == 0, "unexpected NAK"
