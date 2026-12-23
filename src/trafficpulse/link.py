"""PC side of the serial link, plus a simulated board for tests and dry runs."""

from __future__ import annotations

import time

from . import protocol
from .protocol import ProtocolError, Status
from .sequencer import Sequencer, Timing


class BoardLink:
    """Sends phase requests and reads status lines. Works with any object that has
    write(bytes), read(n) -> bytes and in_waiting, such as serial.Serial."""

    def __init__(self, port):
        self.port = port
        self.seq = 0
        self.last_status: Status | None = None
        self.last_status_at: float | None = None
        self.bad_lines = 0
        self._rx = b""  # the start of a line whose end has not arrived yet

    @classmethod
    def open(cls, device: str, baud: int = 9600) -> "BoardLink":
        import serial  # pyserial

        # A Nano resets when DTR is asserted, which would cut the running signal to
        # dark and then all red, so open the port with DTR and RTS low. Some drivers
        # pulse DTR anyway; the wait gives the bootloader time in that case.
        port = serial.Serial(None, baud, timeout=0)
        port.dtr = False
        port.rts = False
        port.port = device
        port.open()
        time.sleep(2.0)
        return cls(port)

    def request(self, phase: int) -> None:
        self.seq += 1
        self.port.write(protocol.request(self.seq, phase))

    def heartbeat(self) -> None:
        self.seq += 1
        self.port.write(protocol.heartbeat(self.seq))

    def poll(self, now: float | None = None) -> Status | None:
        """Read whatever status lines are waiting; return the newest valid one."""
        # At 9600 baud a line takes about 30 ms to arrive, so a poll often lands in the
        # middle of one: keep the unfinished part for the next poll.
        waiting = self.port.in_waiting
        if waiting:
            self._rx += self.port.read(waiting)
        *lines, self._rx = self._rx.split(b"\n")
        if len(self._rx) > protocol.MAX_LINE:  # noise without a newline
            self._rx = b""
            self.bad_lines += 1
        newest = None
        for line in lines:
            try:
                newest = protocol.parse_status(line)
            except ProtocolError:
                self.bad_lines += 1
        if newest:
            self.last_status = newest
            self.last_status_at = now if now is not None else time.monotonic()
        return newest

    def board_alive(self, now: float, timeout_s: float = 1.2) -> bool:
        """True if a status came in recently. The board sends one every 500 ms, so the
        default allows one lost line and no more: the signal may have changed since."""
        return self.last_status_at is not None and now - self.last_status_at <= timeout_s


class SimulatedBoard:
    """A serial-port lookalike that behaves like the firmware, step for step.

    write() only buffers bytes, as the board's UART does. Each step of
    advance() does what the sketch's loop() does at that millis(): read and
    handle complete lines, tick the sequencer, send one status if a valid message
    came in or 500 ms have passed. tests/test_firmware_diff.py runs this and the compiled sketch on the
    same fuzzed input and requires identical lamps and serial output.
    """

    STATUS_EVERY_MS = 500

    def __init__(self, num_phases: int, timing: Timing | None = None):
        self.seq = Sequencer(num_phases, timing)
        self.rx = b""
        self.tx: list[bytes] = []
        self.line = bytearray()
        self.overflow = False
        self.last_seq = 0
        self.last_status_at = 0
        self.reply_due = False
        self.corrupt_next = False

    # serial.Serial interface used by BoardLink
    def write(self, data: bytes) -> int:
        self.rx += data
        return len(data)

    @property
    def in_waiting(self) -> int:
        return sum(len(x) for x in self.tx)

    def read(self, size: int = 1) -> bytes:
        data = b"".join(self.tx)
        self.tx = [data[size:]] if len(data) > size else []
        return data[:size]

    # firmware loop()
    def step(self, ms: int) -> None:
        self.seq.now += ms  # millis() moved on
        self._read_serial()
        self.seq.tick(0)
        if self.reply_due or self.seq.now - self.last_status_at >= self.STATUS_EVERY_MS:
            self._send_status()

    def advance(self, ms: int, step: int = 100) -> None:
        while ms > 0:
            self.step(min(step, ms))
            ms -= step

    def _read_serial(self) -> None:
        data, self.rx = self.rx, b""
        for b in data:
            if b == 0x0D:
                continue
            if b == 0x0A:
                if not self.overflow:
                    self._handle(bytes(self.line))
                self.line.clear()
                self.overflow = False
            elif len(self.line) < protocol.MAX_LINE:
                self.line.append(b)
            else:
                self.overflow = True

    def _handle(self, line: bytes) -> None:
        msg = protocol.board_parse(line)
        if msg is None:
            return
        kind, seq, phase = msg
        if kind == "REQ":
            if not self.seq.on_request(phase):
                return
        else:
            self.seq.on_heartbeat()
        self.last_seq = seq & 0xFFFF  # uint16_t on the board
        self.reply_due = True

    def _send_status(self) -> None:
        line = protocol.status_frame(self.last_seq, self.seq.status())
        if self.corrupt_next:
            line = line.replace(b"STA", b"STX", 1)
            self.corrupt_next = False
        self.tx.append(line)
        self.last_status_at = self.seq.now
        self.reply_due = False
