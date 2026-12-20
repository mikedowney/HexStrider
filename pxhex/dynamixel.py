"""Dynamixel Protocol 2.0: packets, CRC, byte stuffing, a stream parser, a small bus master and the serial port.
Standard library only (termios/fcntl/select), so nothing needs installing on the Pi.

The transport is a tiny interface so the same bus code runs against the real U2D2 and against the simulated servos
used in the tests:
    write(bytes)            send everything
    read_some(timeout) ->   bytes (possibly empty after the timeout); None means "nothing more can arrive" (simulation only)
    flush_input()           drop anything received so far
    close()
"""
import fcntl
import os
import select
import struct
import termios
import time

HEADER = b"\xff\xff\xfd\x00"
INST_PING, INST_READ, INST_WRITE, INST_REG_WRITE, INST_ACTION = 0x01, 0x02, 0x03, 0x04, 0x05
INST_REBOOT, INST_STATUS, INST_SYNC_READ, INST_SYNC_WRITE = 0x08, 0x55, 0x82, 0x83
BROADCAST = 0xFE

def _make_table():
    table = []
    for i in range(256):
        crc = i << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005) if (crc & 0x8000) else (crc << 1)
            crc &= 0xFFFF
        table.append(crc)
    return table

_CRC_TABLE = _make_table()

def crc16(data):
    crc = 0
    for b in bytearray(data):
        crc = ((crc << 8) ^ _CRC_TABLE[((crc >> 8) ^ b) & 0xFF]) & 0xFFFF
    return crc

def stuff(data):
    """Insert an extra 0xFD after every FF FF FD in the parameter bytes, so a packet never contains a false header."""
    out = bytearray()
    for b in bytearray(data):
        out.append(b)
        if b == 0xFD and len(out) >= 3 and out[-3] == 0xFF and out[-2] == 0xFF:
            out.append(0xFD)
    return bytes(out)

def unstuff(data):
    data = bytearray(data)
    out = bytearray()
    i, n = 0, len(data)
    while i < n:
        out.append(data[i])
        if data[i] == 0xFD and len(out) >= 3 and out[-3] == 0xFF and out[-2] == 0xFF and i + 1 < n and data[i + 1] == 0xFD:
            i += 1
        i += 1
    return bytes(out)

def build_packet(pid, inst, params=b""):
    body = stuff(params)
    length = len(body) + 3                      # instruction + parameters + 2 CRC bytes
    pkt = HEADER + bytes(bytearray([pid, length & 0xFF, length >> 8, inst])) + body
    return pkt + struct.pack("<H", crc16(pkt))


class PacketParser(object):
    """Pulls valid packets out of a byte stream: survives garbage, split reads and bad checksums."""
    MAX_LENGTH = 1500

    def __init__(self):
        self.buf = bytearray()
        self.crc_errors = 0
        self.garbage = 0

    def reset(self):
        del self.buf[:]

    def feed(self, data):
        """Returns a list of (id, instruction, params) with the stuffing removed."""
        self.buf += data
        out = []
        while True:
            i = self.buf.find(HEADER)
            if i < 0:
                if len(self.buf) > 3:                       # a header may be split across reads: keep the tail
                    self.garbage += len(self.buf) - 3
                    del self.buf[:-3]
                break
            if i > 0:
                self.garbage += i
                del self.buf[:i]
            if len(self.buf) < 7:
                break
            length = self.buf[5] | (self.buf[6] << 8)
            if length < 3 or length > self.MAX_LENGTH:
                self.garbage += 1
                del self.buf[:1]
                continue
            total = 7 + length
            if len(self.buf) < total:
                break
            frame = bytes(self.buf[:total])
            if crc16(frame[:-2]) != struct.unpack("<H", frame[-2:])[0]:
                self.crc_errors += 1
                del self.buf[:1]
                continue
            del self.buf[:total]
            out.append((frame[4], frame[7], unstuff(frame[8:-2])))
        return out


class BusError(Exception):
    pass


class Bus(object):
    """Bus master. Every method returns what came back; anything missing is simply absent (callers decide what that means)."""

    def __init__(self, transport, base_timeout_s=0.006, per_servo_s=0.0008, clock=time.monotonic):
        self.t = transport
        self.parser = PacketParser()
        self.clock = clock
        self.base_timeout = base_timeout_s
        self.per_servo = per_servo_s
        self.stats = {"tx": 0, "timeouts": 0, "crc_errors": 0}

    # --------------------------------------------------------------- low level
    def _tx(self, pid, inst, params=b""):
        self.t.flush_input()
        self.parser.reset()
        self.t.write(build_packet(pid, inst, params))
        self.stats["tx"] += 1

    def _collect(self, want, timeout):
        out = []
        deadline = self.clock() + timeout
        while len(out) < want:
            remaining = deadline - self.clock()
            if remaining <= 0:
                break
            chunk = self.t.read_some(remaining)
            if chunk is None:
                break
            if chunk:
                for pid, inst, params in self.parser.feed(chunk):
                    if inst == INST_STATUS and len(params) >= 1:
                        out.append((pid, params[0], bytes(params[1:])))
        self.stats["crc_errors"] = self.parser.crc_errors
        if len(out) < want:
            self.stats["timeouts"] += 1
        return out

    def _timeout(self, count, nbytes):
        return self.base_timeout + count * (self.per_servo + (11 + nbytes) * 1e-5)

    # --------------------------------------------------------------- instructions
    def ping(self, pid):
        """-> (model, firmware) or None."""
        self._tx(pid, INST_PING)
        for rid, err, data in self._collect(1, self._timeout(1, 3)):
            if rid == pid and len(data) >= 3:
                return struct.unpack("<HB", data[:3])
        return None

    def read(self, pid, addr, n):
        """-> (error_byte, data) or None."""
        self._tx(pid, INST_READ, struct.pack("<HH", addr, n))
        for rid, err, data in self._collect(1, self._timeout(1, n)):
            if rid == pid and len(data) == n:
                return err, data
        return None

    def write(self, pid, addr, data):
        """-> error byte of the reply, or None if no reply."""
        self._tx(pid, INST_WRITE, struct.pack("<H", addr) + bytes(bytearray(data)))
        for rid, err, _ in self._collect(1, self._timeout(1, 0)):
            if rid == pid:
                return err
        return None

    def sync_read(self, ids, addr, n):
        """-> {id: (error_byte, data)} for the servos that answered correctly."""
        ids = list(ids)
        self._tx(BROADCAST, INST_SYNC_READ, struct.pack("<HH", addr, n) + bytes(bytearray(ids)))
        res = {}
        for rid, err, data in self._collect(len(ids), self._timeout(len(ids), n)):
            if rid in ids and len(data) == n:
                res[rid] = (err, data)
        return res

    def sync_write(self, addr, n, items):
        """items: {id: bytes of length n}. No reply is expected."""
        params = struct.pack("<HH", addr, n)
        for pid in sorted(items):
            d = bytes(bytearray(items[pid]))
            if len(d) != n:
                raise BusError("sync_write: servo %d data is %d bytes, expected %d" % (pid, len(d), n))
            params += bytes(bytearray([pid])) + d
        self._tx(BROADCAST, INST_SYNC_WRITE, params)

    def reboot(self, pid):
        self._tx(pid, INST_REBOOT)
        for rid, err, _ in self._collect(1, 0.05):
            if rid == pid:
                return err
        return None

    def close(self):
        self.t.close()


class SerialTransport(object):
    """The U2D2 (FTDI USB serial) at 1 Mbaud, opened with termios; no pyserial needed."""

    def __init__(self, path, baud=1000000):
        speed = getattr(termios, "B%d" % baud, None)
        if speed is None:
            raise BusError("baud rate %d is not supported by this system's termios" % baud)
        self.path = path
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)     # one controller at a time
        except (IOError, OSError):
            os.close(self.fd)
            raise BusError("%s is already in use by another program (is the old hexapod driver or another pxhex running?)" % path)
        attrs = termios.tcgetattr(self.fd)
        attrs[0] = 0                                               # iflag
        attrs[1] = 0                                               # oflag
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL    # cflag
        attrs[3] = 0                                               # lflag
        attrs[4] = speed
        attrs[5] = speed
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        termios.tcflush(self.fd, termios.TCIOFLUSH)
        self.low_latency = self._set_low_latency()

    def _set_low_latency(self):
        """Ask the FTDI driver for its 1 ms latency timer (the default 16 ms would make every bus read crawl)."""
        try:
            TIOCGSERIAL, TIOCSSERIAL, ASYNC_LOW_LATENCY = 0x541E, 0x541F, 0x2000
            buf = bytearray(72)
            fcntl.ioctl(self.fd, TIOCGSERIAL, buf, True)
            flags = struct.unpack_from("<i", buf, 16)[0]
            struct.pack_into("<i", buf, 16, flags | ASYNC_LOW_LATENCY)
            fcntl.ioctl(self.fd, TIOCSSERIAL, bytes(buf))
            return True
        except (IOError, OSError, struct.error):
            return False

    def latency_timer_ms(self):
        """The FTDI latency timer as the kernel reports it, or None."""
        try:
            name = os.path.basename(os.path.realpath(self.path))
            with open("/sys/bus/usb-serial/devices/%s/latency_timer" % name) as f:
                return int(f.read().strip())
        except (IOError, OSError, ValueError):
            return None

    def write(self, data):
        view = memoryview(bytes(data))
        deadline = time.monotonic() + 0.5
        while len(view):
            try:
                n = os.write(self.fd, view)
                view = view[n:]
            except BlockingIOError:
                if time.monotonic() > deadline:
                    raise BusError("serial write timed out")
                select.select([], [self.fd], [], 0.01)

    def read_some(self, timeout):
        r, _, _ = select.select([self.fd], [], [], max(0.0, timeout))
        if not r:
            return b""
        try:
            return os.read(self.fd, 4096)
        except BlockingIOError:
            return b""

    def flush_input(self):
        termios.tcflush(self.fd, termios.TCIFLUSH)

    def close(self):
        try:
            os.close(self.fd)
        except OSError:
            pass
