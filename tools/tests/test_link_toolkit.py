"""
test_link_toolkit.py -- the link-layer toolkit demos on the golden model.

WHAT IS CHECKED
    CAN 2.0A and USB low-speed are the protocols the toolkit was added for:
    both need bit stuffing and a CRC, USB also NRZI. Each test runs the PEMU
    program on the model and compares the pin waveform, bit for bit, with
    the textbook encoders in tools/pemu/linkref.py (which share no code with
    the model). Receivers are checked on loopback and on frames from the
    reference encoder, including corrupted ones.

TIMING
    8 engine ticks per bit, clock divider 2 -> 16 clocks per bit.
"""
import os

import pytest

from pemu.asm import assemble_file
from pemu.host import ModelHost, pinctrl, pinctrl2, shiftctrl
from pemu import linkref as ref

PROGS = os.path.join(os.path.dirname(__file__), "..", "..", "programs")
CPB = 16                                   # clocks per bit
SET_PINDIRS = 0xE080                        # SET PINDIRS, 0 (OR in the value)


def prog(name):
    return assemble_file(os.path.join(PROGS, name + ".pasm"))


def toolcfg(crc_len, crc_align=0, line_mode=0, stuff_limit=0, stuff_mode=0, stuff_pol=0):
    """TOOLCFG from named fields (docs/registers.md)."""
    return ((crc_len - 1) | (crc_align << 4) | (line_mode << 5) | ((stuff_limit & 7) << 7) |
            (stuff_mode << 10) | (stuff_pol << 11))


CAN_CFG = dict(toolcfg=toolcfg(15, crc_align=1, stuff_limit=5, stuff_mode=1),
               crc_poly=0x4599, crc_init=0, clkdiv_int=2)
USB_CFG = dict(toolcfg=toolcfg(16, line_mode=1, stuff_limit=6, stuff_mode=0, stuff_pol=1),
               crc_poly=0x8005, crc_init=0xFFFF, clkdiv_int=2)


class Bench:
    """ModelHost plus waveform recording and FIFO servicing every clock.

    tx_queue[e]: words still to push into engine e (pushed when there is room),
    rx[e]: words popped from engine e as soon as they appear, so the 4-deep RX
    FIFO never stalls a receiver (a real host polls TSTAT or uses the IRQ)."""

    def __init__(self, line_in=None, loop=None):
        self.levels, self.se0 = [], []
        self.line_in = line_in or []          # external waveform driven into GPIO 14
        self.loop = loop                      # copy GPIO 8 to GPIO 14
        self.t = 0
        self.h = ModelHost(pads=self._pads)
        self.tx_queue = {0: [], 2: []}
        self.rx = {0: [], 2: []}

    def _pads(self, chip):
        out = chip.pad_out
        self.levels.append((out >> 8) & 1)
        self.se0.append((out >> 9) & 1)
        if self.loop:
            v = (out >> 8) & 1
        else:
            v = self.line_in[self.t] if self.t < len(self.line_in) else 1
        self.t += 1
        return v << 14

    def service(self, clocks):
        h = self.h
        for _ in range(clocks):
            for e in (0, 2):
                if self.tx_queue[e] and len(h.chip.engines[e].txf) < 4:
                    h.push(e, self.tx_queue[e].pop(0))
                if h.rx_level(e):
                    self.rx[e].append(h.pop(e))
            h.tick()


def setup_can(b, tx=True, rx=True):
    h = b.h
    if tx:
        h.load(0, prog("can_tx"), progbase=0, jmp_sel=2,
               shiftctrl=shiftctrl(autopull=1, out_right=0),
               pinctrl=pinctrl(out_base=0, out_count=1, set_base=0, set_count=1),
               pinctrl2=pinctrl2(winbase=8), **CAN_CFG)
        h.force(0, SET_PINDIRS | 1)          # GPIO 8 is an output
    if rx:
        h.load(2, prog("can_rx"), progbase=32, jmp_sel=2,
               shiftctrl=shiftctrl(autopush=1, in_right=0),
               pinctrl2=pinctrl2(in_base=0, winbase=14), **CAN_CFG)


def can_rx_expected(frame_bits):
    """Words the receiver pushes: data+CRC bits MSB-first, partial last word
    right-aligned (an empty partial word reads 0), then the CRC residue 0."""
    bits = frame_bits + ref.bits_msb(ref.can_crc15(frame_bits), 15)
    words = [int("".join(map(str, bits[i:i + 16])), 2) for i in range(0, len(bits) - 15, 16)]
    tail = bits[len(words) * 16:]
    words.append(int("".join(map(str, tail)), 2) if tail else 0)
    return words + [0], len(bits)


CAN_FRAMES = [(0x123, [0xDE, 0xAD, 0xBE, 0xEF]),
              (0x000, [0x00, 0xFF, 0x00]),       # long runs: many stuff bits
              (0x7FF, [])]


@pytest.mark.parametrize("ident,data", CAN_FRAMES)
def test_can_tx_waveform_and_loopback_rx(ident, data):
    """Engine 0 sends a CAN frame on GPIO 8; the waveform must equal the
    reference stuffed bit stream; engine 2 receives it on GPIO 14 (loopback)
    and must return the frame bits with a zero CRC residue."""
    b = Bench(loop=True)
    setup_can(b)
    frame = ref.can_frame_bits(ident, data)
    exp_words, m = can_rx_expected(frame)
    b.tx_queue[2] = [m - 1]
    b.tx_queue[0] = [len(frame) - 1] + ref.pack_msb(frame)
    b.h.enable(0b101, restart=0b101)
    wire = ref.can_wire_bits(ident, data)
    b.service(CPB * (len(wire) + 30) + 200)
    got, _ = ref.sample_bits(b.levels, CPB, len(wire) + 10)
    assert got[:len(wire)] == wire, "TX waveform differs from the reference"
    assert got[len(wire):] == [1] * 10, "recessive after the CRC"
    assert b.rx[2] == exp_words
    assert not (b.h.chip.engines[2].err), "no stuff error on a good frame"


def test_can_rx_detects_bit_error_and_stuff_error():
    """A frame from the reference encoder is received correctly; the same
    frame with one flipped data bit leaves a non-zero CRC; a frame with six
    equal bits sets the sticky stuff-error flag."""
    ident, data = 0x2A5, [0x12, 0x34]
    frame = ref.can_frame_bits(ident, data)
    wire = ref.can_wire_bits(ident, data)
    exp_words, m = can_rx_expected(frame)

    def run(wire_bits):
        b = Bench(line_in=ref.levels_to_wave(wire_bits, CPB))
        setup_can(b, tx=False)
        b.tx_queue[2] = [m - 1]
        b.h.enable(0b100, restart=0b100)
        b.service(CPB * (len(wire_bits) + 30))
        return b

    good = run(wire)
    assert good.rx[2] == exp_words and not good.h.chip.engines[2].err

    bad = list(wire)
    k = 25                                     # a bit inside the data field
    bad[k] ^= 1
    b = run(bad)
    assert b.rx[2][-1] != 0, "corrupted frame must leave a non-zero CRC"

    stuffed_err = list(wire)
    # find the first stuff bit and replace it with the wrong value
    run_len, last, idx = 0, None, None
    for i, bit in enumerate(wire):
        run_len = run_len + 1 if bit == last else 1
        last = bit
        if run_len == 5:
            idx = i + 1
            break
    assert idx is not None
    stuffed_err[idx] ^= 1
    b = run(stuffed_err)
    assert b.h.chip.engines[2].err == 1, "wrong stuff bit must set STUFF_ERR"


# ---------------------------------------------------------------------------
# USB low speed
# ---------------------------------------------------------------------------
def setup_usb(b, tx=True, rx=True):
    h = b.h
    if tx:
        h.load(0, prog("usb_ls_tx"), progbase=0, jmp_sel=2,
               shiftctrl=shiftctrl(autopull=1, out_right=1),
               pinctrl=pinctrl(out_base=0, out_count=1, set_base=0, set_count=2),
               pinctrl2=pinctrl2(winbase=8), **USB_CFG)
        h.force(0, SET_PINDIRS | 3)          # GPIO 8 (VO) and 9 (SE0) are outputs
    if rx:
        h.load(2, prog("usb_ls_rx"), progbase=32, jmp_sel=2,
               shiftctrl=shiftctrl(autopush=1, in_right=1),
               pinctrl2=pinctrl2(in_base=0, winbase=14), **USB_CFG)


def usb_tx_words(pid, data):
    words = [len(data) * 8 - 1, 0x80 | (ref.pid_byte(pid) << 8)]
    padded = list(data) + [0] * (len(data) & 1)
    words += [padded[i] | (padded[i + 1] << 8) for i in range(0, len(padded), 2)]
    return words


def usb_rx_expected(pid, data):
    crc = ref.usb_crc16(data)
    body = list(data) + [crc & 0xFF, crc >> 8]
    words = [0x80 | (ref.pid_byte(pid) << 8)]
    words += [body[i] | (body[i + 1] << 8) for i in range(0, len(body) - 1, 2)]
    words.append(body[-1] << 8 if len(body) & 1 else 0)
    return words + [0x800D], len(body) * 8


USB_PACKETS = [(0x3, [0x01, 0x02, 0x03, 0x04]),           # DATA0
               (0xB, [0xFF, 0xFF, 0x7F, 0x00, 0xFE]),     # DATA1, many stuff bits
               (0x3, [0xFF] * 8)]


@pytest.mark.parametrize("pid,data", USB_PACKETS)
def test_usb_ls_tx_waveform_and_loopback_rx(pid, data):
    """Engine 0 sends a USB LS DATA packet; VO must match the reference NRZI
    + stuffed levels, then SE0 for two bit times and J; engine 2 receives on
    loopback and returns PID, payload, CRC and the CRC16 residue 0x800D."""
    b = Bench(loop=True)
    setup_usb(b)
    exp_words, m = usb_rx_expected(pid, data)
    b.tx_queue[2] = [m - 1]
    b.tx_queue[0] = usb_tx_words(pid, data)
    b.h.enable(0b101, restart=0b101)
    lv = ref.usb_line_levels(pid, data)
    b.service(CPB * (len(lv) + 20) + 200)
    got, start = ref.sample_bits(b.levels, CPB, len(lv))
    assert got == lv, "VO waveform differs from the reference"
    se0, _ = ref.sample_bits(b.se0, CPB, len(lv) + 4, start=start)
    assert se0 == [0] * len(lv) + [1, 1, 0, 0], "EOP = SE0, SE0, J"
    assert b.rx[2] == exp_words
    assert not b.h.chip.engines[2].err


def test_usb_ls_rx_from_reference_and_crc_error():
    pid, data = 0xB, [0x55, 0xAA, 0xFF, 0xFF, 0x00]
    exp_words, m = usb_rx_expected(pid, data)
    lv = ref.usb_line_levels(pid, data)

    def run(levels):
        b = Bench(line_in=ref.levels_to_wave(levels, CPB))
        setup_usb(b, tx=False)
        b.tx_queue[2] = [m - 1]
        b.h.enable(0b100, restart=0b100)
        b.service(CPB * (len(levels) + 30))
        return b

    good = run(lv)
    assert good.rx[2] == exp_words
    bad = list(lv)
    bad[30:] = [x ^ 1 for x in bad[30:]]       # one missing transition = one flipped bit
    b = run(bad)
    assert b.rx[2][-1] != 0x800D


# ---------------------------------------------------------------------------
# Edge timestamp unit and MATCH flag
# ---------------------------------------------------------------------------
def test_pulse_capture_measures_exact_widths():
    """An NEC-IR-like burst pattern on GPIO 14: every high and low width must
    come back exactly, in clocks, at full clock resolution."""
    widths = [90, 45, 6, 6, 6, 17, 6, 6, 6, 17, 6]      # alternating low/high, ends low
    wave = [1] * 30
    level = 0
    for w in widths:
        wave += [level] * w
        level ^= 1
    wave += [1] * 50
    b = Bench(line_in=wave)
    b.h.load(2, prog("pulse_capture"), progbase=32,
             shiftctrl=shiftctrl(autopush=1), pinctrl2=pinctrl2(winbase=14),
             toolcfg=(0 << 12) | (1 << 15), edgectrl=3)
    b.h.enable(0b100, restart=0b100)
    b.service(len(wave))
    # The first two stamps are not widths: the synchroniser's reset value 0
    # makes a rising edge at start-up, then comes the idle time before the burst.
    assert b.rx[2][2:] == widths


def test_uart_rx_match_filters_bytes():
    """Only bytes whose high nibble is 0xA pass (MATCH_MASK = 0xF000)."""
    from pemu.peers import UartTx
    data = [0xA1, 0x31, 0xAF, 0xB0, 0xA0]
    tx = UartTx(clocks_per_bit=32, data=data)
    h = ModelHost(pads=lambda chip: tx.step() << 14)
    h.load(1, prog("uart_rx_match"), progbase=0, jmp_sel=1, clkdiv_int=4,
           shiftctrl=shiftctrl(in_right=1), pinctrl2=pinctrl2(winbase=14),
           match_val=0xA000, match_mask=0xF000)
    h.enable(0b10, restart=0b10)
    h.run(len(tx.levels) + 100)
    got = []
    while h.rx_level(1):
        got.append(h.pop(1) >> 8)
    assert got == [0xA1, 0xAF, 0xA0]
