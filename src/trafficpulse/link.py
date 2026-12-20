"""PC side of the serial link, plus a simulated board for tests and dry runs."""

from __future__ import annotations

import time

from . import protocol
from .protocol import ProtocolError, Status
from .sequencer import Sequencer, Timing


class BoardLink:
    """Sends phase requests and reads status lines. Works with any object that has
    write(bytes), readline() -> bytes and in_waiting, such as serial.Serial."""

    def __init__(self, port):
        self.port = port
        self.seq = 0
        self.last_status: Status | None = None
        self.last_status_at: float | None = None
        self.bad_lines = 0

    @classmethod
    def open(cls, device: str, baud: int = 9600) -> "BoardLink":
        import serial  # pyserial

        port = serial.Serial(device, baud, timeout=0)
        time.sleep(2.0)  # opening the port resets a Nano; give the bootloader time
        return cls(port)

    def request(self, phase: int) -> None:
        self.seq += 1
        self.port.write(protocol.request(self.seq, phase))

    def heartbeat(self) -> None:
        self.seq += 1
        self.port.write(protocol.heartbeat(self.seq))

    def poll(self, now: float | None = None) -> Status | None:
        """Read whatever status lines are waiting; return the newest valid one."""
        newest = None
        while self.port.in_waiting:
            line = self.port.readline()
            if not line:
                break
            try:
                newest = protocol.parse_status(line)
            except ProtocolError:
                self.bad_lines += 1
        if newest:
            self.last_status = newest
            self.last_status_at = now if now is not None else time.monotonic()
        return newest

    def board_alive(self, now: float, timeout_s: float = 2.0) -> bool:
        return self.last_status_at is not None and now - self.last_status_at <= timeout_s


class SimulatedBoard:
    """A serial-port lookalike that behaves like the firmware, step for step.

    write() only buffers bytes, as the board's UART does. Each step of
    advance() does what the sketch's loop() does at that millis(): read and
    handle complete lines, tick the sequencer, send a status if 500 ms have
    passed. tests/test_firmware_diff.py runs this and the compiled sketch on the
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
        self.corrupt_next = False

    # serial.Serial interface used by BoardLink
    def write(self, data: bytes) -> int:
        self.rx += data
        return len(data)

    @property
    def in_waiting(self) -> int:
        return sum(len(x) for x in self.tx)

    def readline(self) -> bytes:
        return self.tx.pop(0) if self.tx else b""

    # firmware loop()
    def step(self, ms: int) -> None:
        self.seq.now += ms  # millis() moved on
        self._read_serial()
        self.seq.tick(0)
        if self.seq.now - self.last_status_at >= self.STATUS_EVERY_MS:
            self._send_status()

    def advance(self, ms: int, step: int = 100) -> None:
        for _ in range(ms // step):
            self.step(step)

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
        self.last_seq = seq
        self._send_status()

    def _send_status(self) -> None:
        line = protocol.status_frame(self.last_seq, self.seq.status())
        if self.corrupt_next:
            line = line.replace(b"STA", b"STX", 1)
            self.corrupt_next = False
        self.tx.append(line)
        self.last_status_at = self.seq.now
