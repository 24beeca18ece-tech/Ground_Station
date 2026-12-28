"""
tools/test_uplink_and_receiver.py
=================================

Commands and the link: a command is never held over a dropout, EJECT uses
whichever radio is up, two radios share one raw-CSV clock, and the standalone
receiver decodes frames and only obeys whole commands.

    python -m pytest tools/test_uplink_and_receiver.py -v
"""

from __future__ import annotations

import io
import os
import sys
import time

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import dashboard_ui  # noqa: E402
import serial_worker  # noqa: E402
import standalone_receiver  # noqa: E402
from serial_worker import RawCsvClock, SerialWorker  # noqa: E402
from telemetry_packet import build_frame, parse_frame  # noqa: E402


class FakePort:
    def __init__(self):
        self.written = []
        self.is_open = True

    def write(self, data):
        self.written.append(bytes(data))

    def flush(self):
        pass

    def reset_input_buffer(self):
        pass

    def reset_output_buffer(self):
        pass

    def close(self):
        self.is_open = False


@pytest.fixture(scope="module")
def qapp():
    from PyQt5.QtWidgets import QApplication
    yield QApplication.instance() or QApplication([])


@pytest.fixture
def ports(monkeypatch):
    opened = []

    def open_port(*_args, **_kwargs):
        opened.append(FakePort())
        return opened[-1]

    monkeypatch.setattr(serial_worker.serial, "serial_for_url", open_port)
    return opened


def connected_worker(**kwargs):
    worker = SerialWorker(**kwargs)
    worker.request_connect("COM1", 115200)
    assert worker._open_port("COM1", 115200)
    return worker


# --- uplink ----------------------------------------------------------------

def test_a_queued_eject_does_not_survive_a_dropout(qapp, ports):
    worker = connected_worker()
    results = []
    worker.command_sent.connect(lambda ok, text: results.append((ok, text)))
    assert worker.send_command(b"E", "EJECT")
    worker._close_port("read failed")
    assert worker._open_port("COM1", 115200)
    worker._drain_tx_queue()
    assert ports[-1].written == []
    assert len(results) == 1 and results[0][0] is False


def test_a_command_during_a_dropout_is_refused(qapp, ports):
    worker = connected_worker()
    worker._close_port("read failed")                # still wants to reconnect
    assert worker.send_command(b"E", "EJECT") is False
    assert worker._open_port("COM1", 115200)
    assert worker.send_command(b"E", "EJECT") is True
    worker._drain_tx_queue()
    assert len(ports[-1].written) == 1


@pytest.fixture
def dashboard(qapp, tmp_path, monkeypatch):
    from PyQt5.QtWidgets import QMessageBox
    monkeypatch.setattr(QMessageBox, "exec_", lambda self: QMessageBox.Yes)
    window = dashboard_ui.Dashboard(log_dir=str(tmp_path))
    yield window
    window.close()


@pytest.mark.parametrize("up,expected", [
    (("RX1",), "RX1"), (("RX2",), "RX2"), (("RX1", "RX2"), "RX1")])
def test_eject_goes_through_a_connected_radio(dashboard, monkeypatch, up, expected):
    sent = []
    for rid, worker in dashboard.serial_workers.items():
        monkeypatch.setattr(
            worker, "send_command",
            lambda payload, _d="", rid=rid: sent.append((rid, payload)) or True)
    for rid in up:
        dashboard.on_connection_changed(True, "up", rid)
    dashboard.on_eject_clicked()
    assert sent == [(expected, b"E")]


def test_a_broadcast_is_not_reported_as_delivered(dashboard):
    dashboard.on_transmit_status(1, 0x00)
    last = dashboard.event_log.toPlainText().splitlines()[-1]
    assert "delivered" not in last and "transmitted" in last


def test_reset_clears_both_radios(dashboard):
    for worker in dashboard.serial_workers.values():
        worker.total_frames = 5
    dashboard.clear_session()
    assert [w.total_frames for w in dashboard.serial_workers.values()] == [0, 0]


# --- telemetry -------------------------------------------------------------

def test_two_radios_share_the_raw_csv_clock(qapp, monkeypatch):
    clock = RawCsvClock()
    workers = [SerialWorker(raw_csv_clock=clock) for _ in range(2)]
    packets = []
    now = [1000.0]
    monkeypatch.setattr(serial_worker.time, "time", lambda: now[0])
    record = ("%d,25.09,957.24,477.13,0.21,-0.35,-0.91,0.01,0.03,0.50,"
              "0.000000,0.000000,25.01,26.58,26.90,27.00")
    for worker in workers:
        worker.set_raw_csv_mode(True, "TEST001")
        worker.packet_received.connect(packets.append)
    for i in range(6):
        now[0] = 1000.0 + 1.8 * i
        workers[i % 2]._handle_raw_csv((record % i).encode())
    times = [p.mission_time_s for p in packets]
    assert times == pytest.approx([1.8 * i for i in range(6)])


@pytest.mark.parametrize("dps,ok", [(2115.0, True), (-2115.0, True), (2200.0, False)])
def test_gyro_range_covers_what_the_firmware_sends(dps, ok):
    body = ("2025ASI001,ROCKET,1.00,1,10.0,985.2,27.4,7.85,,,,,0,"
            "0.1,0.1,9.8,%.2f,0,0,3,0,0" % dps)
    assert (parse_frame(build_frame(body)).implausible_reasons() == []) is ok


# --- standalone receiver ---------------------------------------------------

def api_frame(body: bytes) -> bytes:
    return (bytes((0x7E, 0, len(body))) + body
            + bytes((0xFF - (sum(body) & 0xFF),)))


def test_the_receiver_decodes_a_frame_and_rejects_a_damaged_one():
    got = []
    parser = standalone_receiver.XBeeFrameParser(got.append)
    body = b"\x81\x00\x01\x28\x00hello"
    good = api_frame(body)
    for byte in good + good[:-1] + bytes((good[-1] ^ 1,)) + good:
        parser.feed(byte)
    assert got == [body, body]
    assert (parser.good_frames, parser.bad_checksums) == (2, 1)


def run_receiver(monkeypatch, tmp_path, typed, stream=b"", outage=False):
    """Run the real loop until the typed 'q'; return what went to the radio."""
    port = FakePort()
    pending = bytearray(stream)
    type(port).in_waiting = property(lambda self: len(pending))

    def read(count):
        chunk = bytes(pending[:count])
        del pending[:count]
        return chunk

    port.read = read
    attempts = []

    def open_port(**_kwargs):
        attempts.append(1)
        if outage and len(attempts) == 1:
            raise standalone_receiver.serial.SerialException("unplugged")
        return port

    class Keyboard(io.StringIO):
        """Type once connected (or at once, into an outage), then 'q'."""
        def __iter__(self):
            time.sleep(0 if outage else 0.2)
            yield from typed
            time.sleep(0.4)
            yield "q\n"

    monkeypatch.setattr(standalone_receiver.serial, "Serial", open_port)
    monkeypatch.setattr(standalone_receiver, "RECONNECT_S", 0.1)
    monkeypatch.setattr(standalone_receiver.sys, "stdin", Keyboard())
    try:
        with pytest.raises(KeyboardInterrupt):
            standalone_receiver.run("COM1", 115200, str(tmp_path))
    finally:
        del type(port).in_waiting
    return [frame[17:-1] for frame in port.written]


def test_the_receiver_logs_packets_and_sends_typed_commands(monkeypatch, tmp_path):
    frame = build_frame("2025ASI001,ROCKET,1.00,7,10.0,985.2,27.4,7.85,,,,,0,"
                        "0.1,0.1,9.8,0,0,0,3,0,0").strip().encode()
    sent = run_receiver(monkeypatch, tmp_path, ["a\n", "eject\n"],
                        api_frame(b"\x81\x00\x01\x28\x00" + frame))
    assert sent == [b"A", b"E"]
    rows = next(tmp_path.glob("recv_*.csv")).read_text().splitlines()
    assert len(rows) == 2 and ",ROCKET,1.0,7," in rows[1]


def test_the_receiver_rejoins_a_frame_split_over_two_packets(monkeypatch, tmp_path):
    frame = build_frame("2025ASI001,ROCKET,1.00,7,10.0,985.2,27.4,7.85,082043.00,"
                        "26.721863,84.307782,480.7,10,-1.816,-0.151,12.158,-8.29,"
                        "-13.81,12.24,3,0,0").strip().encode() + b"\r\n"
    parts = [api_frame(b"\x81\x00\x01\x28\x00" + p)
             for p in (frame[:100], frame[100:])]
    # The second copy lost its first half and must be skipped.
    run_receiver(monkeypatch, tmp_path, [], b"".join(parts + parts[1:] + parts))
    rows = next(tmp_path.glob("recv_*.csv")).read_text().splitlines()
    assert len(rows) == 3 and all("26.721863,84.307782" in r for r in rows[1:])


def test_a_word_starting_with_e_is_not_an_eject(monkeypatch, tmp_path):
    assert run_receiver(monkeypatch, tmp_path, ["end\n", "abort\n", "\n"]) == []


def test_the_receiver_forgets_commands_typed_while_disconnected(monkeypatch, tmp_path):
    assert run_receiver(monkeypatch, tmp_path, ["e\n"], outage=True) == []
