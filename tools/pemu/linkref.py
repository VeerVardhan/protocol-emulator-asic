"""
linkref.py -- textbook reference encoders for CAN and USB low-speed.

WHY
    The toolkit demos (programs/can_*.pasm, usb_ls_*.pasm) must be checked
    against something that does NOT share code or structure with PEMU's CRC,
    stuffing and line-coding units. Everything here is written straight from
    the protocol specifications, in the simplest possible form (bit lists,
    a reflected table-free CRC for USB as in the USB 2.0 spec appendix), so a
    shared misunderstanding between model, RTL and reference is unlikely.
"""


# ---------------------------------------------------------------------------
# CAN 2.0A (ISO 11898-1)
# ---------------------------------------------------------------------------
def can_crc15(bits):
    """CRC-15 as specified in ISO 11898-1 (pseudo-code transcribed)."""
    crc = 0
    for b in bits:
        nxt = b ^ ((crc >> 14) & 1)
        crc = (crc << 1) & 0x7FFF
        if nxt:
            crc ^= 0x4599
    return crc


def bits_msb(value, n):
    """n bits of value, most significant first."""
    return [(value >> (n - 1 - i)) & 1 for i in range(n)]


def can_frame_bits(ident, data, rtr=0):
    """SOF .. end of data field of a standard data frame (unstuffed)."""
    assert 0 <= ident < 2048 and len(data) <= 8
    bits = [0]                                   # SOF (dominant)
    bits += bits_msb(ident, 11)                  # identifier
    bits += [rtr, 0, 0]                          # RTR, IDE, r0
    bits += bits_msb(len(data), 4)               # DLC
    for byte in data:
        bits += bits_msb(byte, 8)
    return bits


def stuff_equal(bits, limit):
    """CAN stuffing: after `limit` equal bits insert the complement."""
    out, run, last = [], 0, None
    for b in bits:
        out.append(b)
        run = run + 1 if b == last else 1
        last = b
        if run == limit:
            out.append(b ^ 1)
            last, run = b ^ 1, 1
    return out


def can_wire_bits(ident, data):
    """Stuffed bit sequence on the bus from SOF to the last CRC bit
    (including a stuff bit that follows the CRC, as the standard requires)."""
    frame = can_frame_bits(ident, data)
    return stuff_equal(frame + bits_msb(can_crc15(frame), 15), 5)


def pack_msb(bits):
    """Pack bits MSB-first into 16-bit words (last word zero-padded)."""
    words = []
    for i in range(0, len(bits), 16):
        chunk = bits[i:i + 16] + [0] * (16 - len(bits[i:i + 16]))
        words.append(int("".join(map(str, chunk)), 2))
    return words


# ---------------------------------------------------------------------------
# USB 2.0 low speed
# ---------------------------------------------------------------------------
def usb_crc16(data):
    """CRC16 of a data payload (USB 2.0 section 8.3.5): reflected poly 0xA001,
    init 0xFFFF, result complemented. Sent low byte first, LSB first."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc ^ 0xFFFF


def bits_lsb(value, n):
    return [(value >> i) & 1 for i in range(n)]


def usb_packet_bits(pid, data):
    """SYNC, PID, payload, CRC16 as logical bits in wire order (unstuffed)."""
    bits = bits_lsb(0x80, 8) + bits_lsb(pid | ((pid ^ 0xF) << 4), 8)
    for byte in data:
        bits += bits_lsb(byte, 8)
    return bits + bits_lsb(usb_crc16(data), 16)


def stuff_ones(bits, limit=6):
    """USB stuffing: a 0 after `limit` consecutive 1s."""
    out, run = [], 0
    for b in bits:
        out.append(b)
        run = run + 1 if b else 0
        if run == limit:
            out.append(0)
            run = 0
    return out


def nrzi(bits, level=1):
    """NRZI: a 0 toggles the line, a 1 keeps it. level 1 = J (idle)."""
    out = []
    for b in bits:
        if not b:
            level ^= 1
        out.append(level)
    return out


def usb_line_levels(pid, data):
    """Line levels (1 = J, 0 = K) from SYNC to the last CRC bit."""
    return nrzi(stuff_ones(usb_packet_bits(pid, data)))


def pid_byte(pid):
    return pid | ((pid ^ 0xF) << 4)


# ---------------------------------------------------------------------------
# Waveform helpers
# ---------------------------------------------------------------------------
def sample_bits(levels, clocks_per_bit, nbits, start=None):
    """Sample a per-clock waveform at mid-bit, starting at the first falling
    edge (SOF for CAN, first K of SYNC for USB)."""
    if start is None:
        start = next(i for i in range(1, len(levels)) if levels[i - 1] == 1 and levels[i] == 0)
    return [levels[start + clocks_per_bit // 2 + k * clocks_per_bit] for k in range(nbits)], start


def levels_to_wave(levels, clocks_per_bit, idle=1, pre=40):
    """Per-clock waveform for a bit-level sequence (used by peer drivers)."""
    wave = [idle] * pre
    for lv in levels:
        wave += [lv] * clocks_per_bit
    return wave + [idle] * (20 * clocks_per_bit)
