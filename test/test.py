"""
test.py -- top-level tests of tt_um_veervardhan_pemu through the real SPI link.

These run in the template's GitHub Action (RTL) and again on the gate-level
netlist (GATES=yes), so they are the end-to-end proof that the chip works:
    test_id_and_memory : SPI framing, register map, instruction memory
    test_uart_tx       : the unmodified pico-examples uart_tx program, checked
                         by an independent UART receiver written here
"""
import os
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
from pemu.asm import assemble  # noqa: E402
from pemu_host import SpiHost, load  # noqa: E402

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
