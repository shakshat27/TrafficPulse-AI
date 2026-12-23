import pytest

from trafficpulse import protocol
from trafficpulse.link import BoardLink, SimulatedBoard
from trafficpulse.protocol import ProtocolError
from trafficpulse.sequencer import HEARTBEAT_TIMEOUT_MS, STARTUP_ALL_RED_MS


def test_frame_round_trip_and_nmea_checksum():
    line = protocol.request(7, 1)
    assert line == b"$REQ,7,1*" + protocol.checksum("REQ,7,1").encode() + b"\n"
    assert protocol.parse(line) == ["REQ", "7", "1"]
    # known NMEA-style value: XOR of "HB,1"
    x = 0
    for c in "HB,1":
        x ^= ord(c)
    assert protocol.heartbeat(1) == f"$HB,1*{x:02X}\n".encode()


@pytest.mark.parametrize("bad", [b"REQ,1,1*00\n", b"$REQ,1,1\n", b"$REQ,1,1*00\n", b"$" + b"A" * 80 + b"*00\n"])
def test_garbage_rejected(bad):
    with pytest.raises(ProtocolError):
        protocol.parse(bad)


def test_status_parse_validates_fields():
    good = protocol.status_frame(3, {"mode": "A", "phase": 1, "interval": "G", "elapsed_ms": 1200})
    s = protocol.parse_status(good)
    assert (s.seq, s.mode, s.phase, s.interval, s.elapsed_ms) == (3, "A", 1, "G", 1200)
    with pytest.raises(ProtocolError):
        protocol.parse_status(protocol.frame("STA", 1, "Z", 0, "G", 0))


def test_link_drives_simulated_board_and_reads_status():
    board = SimulatedBoard(2)
    link = BoardLink(board)
    board.advance(STARTUP_ALL_RED_MS + 100)
    link.request(1)
    board.step(100)  # the board reads serial on its next loop()
    st = link.poll(now=0.0)
    assert st and st.mode == "A" and st.seq == 1
    for i in range(200):  # 20 s with requests every 100 ms
        link.request(1)
        board.advance(100)
    link.poll(now=1.0)
    assert link.last_status.phase == 1 and link.last_status.interval == "G"


def test_corrupt_status_lines_are_counted_not_trusted():
    board = SimulatedBoard(2)
    link = BoardLink(board)
    board.corrupt_next = True
    link.heartbeat()
    board.step(100)
    assert link.poll(now=0.0) is None and link.bad_lines == 1


def test_board_ignores_corrupt_requests_and_falls_back():
    board = SimulatedBoard(2)
    board.advance(STARTUP_ALL_RED_MS + 100)
    board.write(b"$REQ,1,1*00\n")  # bad checksum
    board.write(b"$REQ,1,7*" + protocol.checksum("REQ,1,7").encode() + b"\n")  # phase out of range
    board.tx.clear()
    board.step(100)
    assert board.tx == []  # neither line was accepted, so no reply (next periodic status is 500 ms away)
    board.advance(HEARTBEAT_TIMEOUT_MS + 500)
    assert board.seq.mode == "F" and board.seq.requested is None


def test_board_alive_window():
    board = SimulatedBoard(2)
    link = BoardLink(board)
    link.heartbeat()
    board.step(100)
    link.poll(now=10.0)
    assert link.board_alive(11.0) and not link.board_alive(13.0)


def test_status_line_arriving_in_pieces_is_read_whole():
    class Port:
        buf = b""

        @property
        def in_waiting(self):
            return len(self.buf)

        def read(self, n):
            out, self.buf = self.buf[:n], self.buf[n:]
            return out

    port = Port()
    link = BoardLink(port)
    line = protocol.status_frame(3, {"mode": "A", "phase": 1, "interval": "G", "elapsed_ms": 1200})
    for cut in range(1, len(line)):
        port.buf = line[:cut]
        assert link.poll(now=0.0) is None
        port.buf = line[cut:]
        assert link.poll(now=float(cut)).elapsed_ms == 1200
    assert link.bad_lines == 0
    port.buf = b"x" * 500  # noise that never ends a line does not pile up
    link.poll(now=0.0)
    port.buf = line
    assert link.poll(now=0.0).seq == 3 and link.bad_lines == 1
