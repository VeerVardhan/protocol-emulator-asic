"""
peers.py -- independent models of the devices PEMU talks to.

WHY THEY ARE INDEPENDENT
    These peers are written from the protocol specifications (UART framing,
    SPI mode 0, I2C start/stop/ACK rules), not from PEMU's programs. When a
    PEMU program passes against them, it is the protocol that is checked,
    not just agreement between two of our own pieces of code.

Each peer has step(bus) called once per chip clock with the current line
levels, and reports what it wants to drive.
"""


class UartRx:
    """8N1 UART receiver sampling a line in the middle of each bit."""

    def __init__(self, clocks_per_bit):
        self.cpb = clocks_per_bit
        self.bytes = []
        self.errors = 0
        self._t = None             # clocks since the start bit edge
        self._prev = 1
        self._seen_idle = False

    def step(self, line):
        if not self._seen_idle:            # ignore the line until it first idles high
            self._seen_idle = bool(line)
            self._prev = line
            return
        if self._t is None:
            if self._prev == 1 and line == 0:
                self._t, self._val = 0, 0
        else:
            self._t += 1
            k, phase = divmod(self._t, self.cpb)
            if phase == self.cpb // 2:
                if k == 0 and line != 0:
                    self._t = None             # glitch, not a start bit
                elif 1 <= k <= 8:
                    self._val |= line << (k - 1)
                elif k == 9:
                    if line:
                        self.bytes.append(self._val)
                    else:
                        self.errors += 1
                    self._t = None
        self._prev = line


class UartTx:
    """8N1 UART transmitter producing a line level per clock."""

    def __init__(self, clocks_per_bit, data):
        self.cpb = clocks_per_bit
        bits = []
        for b in data:
            bits += [0] + [(b >> i) & 1 for i in range(8)] + [1]
        self.levels = [1] * (2 * clocks_per_bit) + [v for v in bits for _ in range(clocks_per_bit)]
        self.t = 0

    def step(self):
        v = self.levels[self.t] if self.t < len(self.levels) else 1
        self.t += 1
        return v


class SpiPeripheral:
    """SPI mode 0 peripheral (CPOL 0, CPHA 0), MSB first, always selected.

    Samples MOSI on SCK rising edges and changes MISO after falling edges.
    Sends the bytes in `reply` (then 0xFF).
    """

    def __init__(self, reply):
        self.reply = list(reply)
        self.received = []
        self._prev_sck = 0
        self._bit = 0
        self._in = 0
        self._out = self.reply.pop(0) if self.reply else 0xFF
        self.miso = (self._out >> 7) & 1

    def step(self, sck, mosi):
        if sck and not self._prev_sck:                 # rising: sample
            self._in = (self._in << 1) | mosi
            self._bit += 1
            if self._bit == 8:
                self.received.append(self._in & 0xFF)
                self._in, self._bit = 0, 0
        if not sck and self._prev_sck:                 # falling: next bit out
            if self._bit == 0:
                self._out = self.reply.pop(0) if self.reply else 0xFF
                self.miso = (self._out >> 7) & 1
            else:
                self.miso = (self._out >> (7 - self._bit)) & 1
        self._prev_sck = sck
        return self.miso


class I2cTarget:
    """I2C target (7-bit address) with a register-less byte buffer.

    Writes are appended to `written`; reads return bytes from `read_data`.
    It ACKs its own address and every written byte, and drives SDA only
    while SCL is low, as the specification requires.
    """

    def __init__(self, address, read_data=()):
        self.addr = address
        self.read_data = list(read_data)
        self.written = []
        self.transactions = []         # ('w'|'r', [bytes]) per START..STOP
        self.sda_low = False           # what this target drives (open drain)
        self._p_scl = self._p_sda = 1
        self._state = "idle"
        self._bits = self._val = 0
        self._cur = None

    def step(self, scl, sda):
        # START / STOP: SDA changes while SCL is high.
        if scl and self._p_scl and sda != self._p_sda:
            if not sda:                                   # START or repeated START
                if self._cur:
                    self.transactions.append(self._cur)
                self._cur = None
                self._state, self._bits, self._val = "addr", 0, 0
                self.sda_low = False
            else:                                         # STOP
                if self._cur:
                    self.transactions.append(self._cur)
                self._cur = None
                self._state = "idle"
                self.sda_low = False
        elif scl and not self._p_scl:                     # SCL rising: sample
            if self._state in ("addr", "write"):
                self._val = (self._val << 1) | sda
                self._bits += 1
            elif self._state == "read_ack":
                self._master_nack = sda
        elif not scl and self._p_scl:                     # SCL falling: drive next bit
            self._on_fall()
        self._p_scl, self._p_sda = scl, sda
        return 0 if self.sda_low else 1

    def _on_fall(self):
        st = self._state
        if st in ("addr", "write") and self._bits == 8:
            byte = self._val & 0xFF
            if st == "addr":
                if (byte >> 1) == self.addr:
                    self._rw = byte & 1
                    self._cur = ("r" if self._rw else "w", [])
                    self._state = "ack_addr"
                    self.sda_low = True                    # ACK
                else:
                    self._state = "idle"
            else:
                self.written.append(byte)
                self._cur[1].append(byte)
                self._state = "ack_data"
                self.sda_low = True
            self._bits, self._val = 0, 0
        elif st in ("ack_addr", "ack_data"):
            self.sda_low = False
            if st == "ack_addr" and self._rw:
                self._start_read_byte()
            else:
                self._state = "write"
        elif st == "read":
            self._bits += 1
            if self._bits == 8:
                self.sda_low = False                       # release for the master's ACK
                self._state = "read_ack"
            else:
                self.sda_low = not ((self._tx >> (7 - self._bits)) & 1)
        elif st == "read_ack":
            if getattr(self, "_master_nack", 1):
                self._state = "idle"
                self.sda_low = False
            else:
                self._start_read_byte()

    def _start_read_byte(self):
        self._tx = self.read_data.pop(0) if self.read_data else 0xFF
        self._cur[1].append(self._tx)
        self._state, self._bits = "read", 0
        self.sda_low = not ((self._tx >> 7) & 1)
