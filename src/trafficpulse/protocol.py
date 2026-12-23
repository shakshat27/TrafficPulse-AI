"""Line protocol between the PC and the controller board (9600 baud, ASCII).

PC -> board   $REQ,<seq>,<phase>*<cs>\\n      request a phase; also the heartbeat
              $HB,<seq>*<cs>\\n               heartbeat only (keep adaptive mode)
board -> PC   $STA,<seq>,<mode>,<phase>,<interval>,<elapsed_ms>*<cs>\\n
              sent in answer to valid messages (one answer per
              board loop, however many arrived) and every 500 ms
              mode: A adaptive | F fallback; interval: G | Y | R

<cs> is the XOR of every character between '$' and '*', as two uppercase hex
digits (the NMEA scheme). Lines with a bad checksum or an unknown shape are
dropped silently by both ends; a dropped request is simply a missed heartbeat.
"""

from __future__ import annotations

from dataclasses import dataclass

MAX_LINE = 64


def checksum(body: str) -> str:
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return f"{cs:02X}"


def frame(*fields: object) -> bytes:
    body = ",".join(str(f) for f in fields)
    return f"${body}*{checksum(body)}\n".encode("ascii")


class ProtocolError(ValueError):
    pass


def parse(line: bytes | str) -> list[str]:
    text = line.decode("ascii", "replace") if isinstance(line, bytes) else line
    text = text.strip()
    if len(text) > MAX_LINE or not text.startswith("$") or "*" not in text:
        raise ProtocolError("not a frame")
    body, cs = text[1:].rsplit("*", 1)
    if cs.upper() != checksum(body):
        raise ProtocolError("bad checksum")
    return body.split(",")


_HEX = "0123456789ABCDEFabcdef"


def _uint(text: str) -> int | None:
    """Digits only, at most 100000: the firmware's parseUInt."""
    if not text or any(c not in "0123456789" for c in text):
        return None
    v = 0
    for c in text:
        v = v * 10 + ord(c) - 48
        if v > 100_000:
            return None
    return v


def board_parse(line: bytes) -> tuple[str, int, int | None] | None:
    """Parse one PC -> board line exactly as the firmware's handleLine() does.

    `line` excludes the newline; '\r' bytes are already removed and lines longer
    than MAX_LINE are already dropped by the reader. Returns (kind, seq, phase)
    or None. `tests/test_firmware_diff.py` fuzzes this against the compiled sketch.
    """
    try:
        s = line.decode("latin-1")
    except UnicodeDecodeError:  # pragma: no cover - latin-1 decodes everything
        return None
    if len(s) < 4 or s[0] != "$":
        return None
    star = s.find("*")
    if star < 0 or len(s) - star != 3:
        return None
    hi, lo = s[star + 1], s[star + 2]
    if hi not in _HEX or lo not in _HEX or int(hi + lo, 16) != int(checksum(s[1:star]), 16):
        return None
    body = s[1:star]
    c1 = body.find(",")
    if c1 < 0:
        return None
    head, rest = body[:c1], body[c1 + 1:]
    if head == "REQ":
        c2 = rest.find(",")
        if c2 < 0:
            return None
        seq, phase = _uint(rest[:c2]), _uint(rest[c2 + 1:])
        return None if seq is None or phase is None else ("REQ", seq, phase)
    if head == "HB":
        seq = _uint(rest)
        return None if seq is None else ("HB", seq, None)
    return None


def request(seq: int, phase: int) -> bytes:
    return frame("REQ", seq % 10000, phase)


def heartbeat(seq: int) -> bytes:
    return frame("HB", seq % 10000)


@dataclass
class Status:
    seq: int
    mode: str
    phase: int
    interval: str
    elapsed_ms: int


def parse_status(line: bytes | str) -> Status:
    f = parse(line)
    if len(f) != 6 or f[0] != "STA" or f[2] not in ("A", "F") or f[4] not in ("G", "Y", "R"):
        raise ProtocolError("not a status frame")
    try:
        return Status(int(f[1]), f[2], int(f[3]), f[4], int(f[5]))
    except ValueError as e:
        raise ProtocolError("bad number") from e


def status_frame(seq: int, s: dict) -> bytes:
    # No modulo: the board echoes whatever sequence number it last accepted.
    return frame("STA", seq, s["mode"], s["phase"], s["interval"], s["elapsed_ms"])
