"""
test_protocols.py -- protocol programs on the golden model, against
independent peer models (tools/pemu/peers.py).

Each test is a small system: PEMU's model, its GPIO pads, and one or more
peers wired to those pads clock by clock. Passing means the program, the ISA
semantics and the host procedure together really implement the protocol.
The same programs run on the RTL in test/ (cocotb); the lockstep test proves
RTL and model are cycle-identical.
"""
import os

from pemu.asm import assemble_file
from pemu.host import ModelHost, clkdiv, pinctrl, pinctrl2, shiftctrl
from pemu.peers import I2cTarget, SpiPeripheral, UartRx, UartTx

PROGS = os.path.join(os.path.dirname(__file__), "..", "..", "programs")


def prog(name):
    return assemble_file(os.path.join(PROGS, name + ".pasm"))


def bit(v, i):
    return (v >> i) & 1


# ---------------------------------------------------------------------------
# UART
# ---------------------------------------------------------------------------
def test_uart_tx_and_rx_loopback():
    """Engine 0 sends on GPIO 8, the wire loops to GPIO 14, engine 1 receives.
    An independent UART receiver also watches GPIO 8. Both engines run at once
    from different parts of instruction memory."""
    rx_peer = UartRx(clocks_per_bit=32)

    def pads(chip):
        line = bit(chip.pad_out, 8)
        rx_peer.step(line)
        return line << 14                        # loop GPIO 8 -> GPIO 14

    h = ModelHost(pads=pads)
    tx, rx = prog("uart_tx"), prog("uart_rx")
    # TX: 8 ticks per bit, divider 4 -> 32 clocks per bit. OUT and side-set on window pin 0.
    h.load(0, tx, progbase=0, clkdiv_int=4, shiftctrl=shiftctrl(out_right=1),
           pinctrl=pinctrl(out_base=0, out_count=1, sideset_base=0), pinctrl2=pinctrl2(winbase=8))
    # RX: 8x oversampling, same divider. Input and JMP pin are window pin 0 = GPIO 14.
    h.load(1, rx, progbase=8, clkdiv_int=4, shiftctrl=shiftctrl(in_right=1),
           pinctrl2=pinctrl2(in_base=0, jmp_pin=0, winbase=14))
    h.owners({8: 0})
    data = [0x55, 0xA3, 0x00, 0xFF, 0x0F]
    # Start the transmitter first so the line idles high before the receiver
    # looks at it (a real host does the same, or sets the pin with a forced SET).
    h.enable(0b01, restart=0b01)
    h.run(100)
    h.enable(0b11, restart=0b10)
    got = []
    for b in data:
        h.run_until(lambda: len(h.chip.engines[0].txf) < 4)
        h.push(0, b)
    h.run_until(lambda: len(rx_peer.bytes) == len(data), limit=40000)
    h.run(200)
    while h.rx_level(1):
        got.append(h.pop(1) >> 8)                # 8 bits shifted right into a 16-bit ISR
    assert rx_peer.bytes == data and rx_peer.errors == 0
    assert got == data


def test_uart_rx_from_external_device():
    """An external UART transmitter drives GPIO 14; engine 1 receives at a
    fractional divider (4.0625) to show the receiver tolerates ~1.5% error."""
    data = [0xA5, 0x3C, 0x81]
    tx_peer = UartTx(clocks_per_bit=32, data=data)
    h = ModelHost(pads=lambda chip: tx_peer.step() << 14)
    i, f = clkdiv(4.0625)
    h.load(1, prog("uart_rx"), progbase=0, clkdiv_int=i, clkdiv_frac=f,
           shiftctrl=shiftctrl(in_right=1), pinctrl2=pinctrl2(winbase=14))
    h.enable(0b10, restart=0b10)
    h.run(len(tx_peer.levels) + 100)
    got = []
    while h.rx_level(1):
        got.append(h.pop(1) >> 8)
    assert got == data


# ---------------------------------------------------------------------------
# SPI controller, mode 0
# ---------------------------------------------------------------------------
def test_spi_controller_mode0():
    """pico-examples spi_cpha0 (2 instructions) against a mode-0 peripheral.
    SCK = GPIO 8, MOSI = GPIO 9, MISO = GPIO 14 (window pins 0, 1, 6)."""
    reply = [0x9A, 0x00, 0xFF, 0x5C]
    periph = SpiPeripheral(reply)

    def pads(chip):
        miso = periph.step(bit(chip.pad_out, 8), bit(chip.pad_out, 9))
        return miso << 14

    h = ModelHost(pads=pads)
    h.load(0, prog("spi_cpha0"), clkdiv_int=2,
           shiftctrl=shiftctrl(autopush=1, autopull=1, push_thresh=8, pull_thresh=8),
           pinctrl=pinctrl(out_base=1, out_count=1, sideset_base=0),
           pinctrl2=pinctrl2(in_base=6, winbase=8))
    sent = [0x3C, 0xA5, 0x00, 0xFF]
    h.enable(0b1, restart=0b1)
    got = []
    for b in sent:
        h.push(0, b << 8)                         # MSB-first: the byte goes in the top of the 16-bit OSR
        h.run_until(lambda: h.rx_level(0) > 0, limit=5000)
        got.append(h.pop(0) & 0xFF)
    assert periph.received == sent
    assert got == reply


# ---------------------------------------------------------------------------
# I2C controller
# ---------------------------------------------------------------------------
class I2cHost:
    """The host-side procedure of pico-examples pio_i2c.c, for PEMU."""

    def __init__(self, h, engine, ctrl_words):
        self.h, self.e = h, engine
        sc0sd0, sc0sd1, sc1sd0, sc1sd1 = ctrl_words
        self.start_seq = [1 << 10, sc1sd0, sc0sd0]
        self.stop_seq = [2 << 10, sc0sd0, sc1sd0, sc1sd1]
        self.rx = []

    def put(self, word):
        """Push one FIFO word, draining the RX FIFO while waiting for space."""
        h = self.h
        while len(h.chip.engines[self.e].txf) >= 4:
            self.drain()
            h.tick()
        h.push(self.e, word)
        self.drain()

    def drain(self):
        while self.h.rx_level(self.e):
            self.rx.append(self.h.pop(self.e) & 0xFF)

    def idle(self):
        h, e = self.h, self.e
        en = h.chip.engines[e]
        h.run_until(lambda: not en.txf and en.pc in (12,) and en.osr_cnt >= 16, limit=200000)
        h.run(200)
        self.drain()

    def write(self, addr, data):
        for w in self.start_seq: self.put(w)
        self.put(((addr << 1) << 1) | 1)
        for i, b in enumerate(data):
            self.put((b << 1) | (int(i == len(data) - 1) << 9) | 1)
        for w in self.stop_seq: self.put(w)
        self.idle()

    def read(self, addr, n):
        self.rx = []
        for w in self.start_seq: self.put(w)
        self.put((((addr << 1) | 1) << 1) | 1)
        for i in range(n):
            last = i == n - 1
            self.put((0xFF << 1) | (int(last) << 9) | int(last))
        for w in self.stop_seq: self.put(w)
        self.idle()
        return self.rx[1:]                           # first entry is the address byte echo


def make_i2c(target):
    def pads(chip):
        # Wired-AND bus with pull-ups: low if PEMU or the target pulls low.
        sda_chip = 0 if bit(chip.pad_oe, 0) and not bit(chip.pad_out, 0) else 1
        scl = 0 if bit(chip.pad_oe, 1) and not bit(chip.pad_out, 1) else 1
        sda = sda_chip & make_i2c.last_target
        make_i2c.last_target = target.step(scl, sda)
        return (sda & make_i2c.last_target) | (scl << 1)
    make_i2c.last_target = 1

    h = ModelHost(pads=pads)
    p = prog("i2c")
    ctrl = prog("i2c_ctrl").words
    h.load(0, p, clkdiv_int=2,
           shiftctrl=shiftctrl(autopush=1, autopull=1, push_thresh=8, pull_thresh=16),
           pinctrl=pinctrl(out_base=0, out_count=1, set_base=0, set_count=2, sideset_base=1),
           pinctrl2=pinctrl2(in_base=0, jmp_pin=0, winbase=0))
    h.write(0x09, 0b11)                                # GPIO 0, 1 open-drain
    # Engine disabled: release both lines, enable the drivers, jump to entry_point.
    set_pins_3, set_dirs_3 = 0xE003, 0xE083
    h.force(0, set_pins_3, set_dirs_3, 0x0000 | p.labels["entry_point"])
    h.write(h.reg(0, "pinctrl"), pinctrl(out_base=0, out_count=1, set_base=0, set_count=1, sideset_base=1))
    h.enable(0b1)
    return h, I2cHost(h, 0, ctrl)


def test_i2c_write_and_read():
    target = I2cTarget(0x50, read_data=[0xDE, 0xAD, 0xBE])
    h, i2c = make_i2c(target)
    i2c.write(0x50, [0x12, 0x34, 0x56])
    assert target.transactions[-1] == ("w", [0x12, 0x34, 0x56])
    got = i2c.read(0x50, 3)
    assert got == [0xDE, 0xAD, 0xBE]
    assert target.transactions[-1] == ("r", [0xDE, 0xAD, 0xBE])
    assert h.chip.irq_flags == 0                      # no NAK


def test_i2c_nak_raises_irq():
    """Writing to an absent address: the program stops and raises IRQ 0."""
    target = I2cTarget(0x50)
    h, i2c = make_i2c(target)
    for w in i2c.start_seq: i2c.put(w)
    i2c.put(((0x23 << 1) << 1) | 1)
    h.run(3000)
    assert h.chip.irq_flags & 1
