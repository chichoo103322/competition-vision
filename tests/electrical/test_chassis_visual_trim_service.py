from collections import deque
import struct
from types import SimpleNamespace

from pi_vision import electrical_protocol as protocol
from tools.chassis_visual_trim_service import (
    COMPLETE, CONTROLLER_POLL_S, MOVE, QUERY, TRIM_COMMAND, TRIM_STATUS, TrimLink, run_trim_session,
)


class TrimFirmware:
    def __init__(self):
        self.rx = b''
        self.commands = []
        self.command = 0
        self.state = 1
        self.reports = deque()

    def write(self, data):
        ((kind, seq, payload),) = protocol.Decoder().feed(data)
        assert kind == TRIM_COMMAND
        session, command, op, dx, dy = struct.unpack('<IIBii', payload)
        self.commands.append((session, command, op, dx, dy))
        if op == QUERY:
            # Firmware sends the correlated status first, followed by the route ACK.
            state, command_id = self.reports.popleft() if self.reports else (self.state, self.command)
            status = struct.pack('<IIBBI', 2, command_id, state, 0, 46125)
            self.rx += protocol.frame(TRIM_STATUS, seq, status)
        elif op == MOVE:
            self.command = command
            self.state = 3
            self.reports.extend(((2, command), (3, command - 1)))
        elif op == COMPLETE:
            self.state = 4
            self.command = command
        ack = bytes((TRIM_COMMAND, 0)) + bytes(34)
        self.rx += protocol.frame(protocol.ACK, seq, ack)
        return len(data)

    def read(self, size):
        data, self.rx = self.rx[:size], self.rx[size:]
        return data


def test_compatible_wire_frames_match_observed_firmware():
    link = TrimLink(TrimFirmware())
    status = link.request(QUERY)
    assert status == dict(session_id=2, command_id=0, state='WAIT_VISION', reason='NONE', tick_ms=46125)
    assert link.transport.commands == [(0, 0, QUERY, 0, 0)]


def test_trim_waits_for_matching_settled_then_confirms_on_new_frames():
    firmware = TrimFirmware()
    link = TrimLink(firmware)
    clock = [100.0]
    observations = []
    events = []

    def measure(observe):
        observations.append(observe['observe_since'])
        delta = (-31.2, 8.7, 0) if len(observations) == 1 else (0.1, -.1, 0)
        return delta, dict(ring_source='position_3')

    tuner = SimpleNamespace(_compute_visual_delta=measure, visual_tolerance_mm=6, max_attempts=2,
                            settle_after_move_s=.5, move_timeout_s=10)
    result = run_trim_session(link, tuner, 104, dict(session_id=2),
                              lambda name, **item: events.append(name), clock=lambda: clock[0],
                              sleep=lambda duration: clock.__setitem__(0, clock[0] + duration))
    assert result['state'] == 'DONE'
    assert observations == [100.0, 100.0 + 3 * CONTROLLER_POLL_S + 0.5]
    assert events == ['TRIM_RUNNING', 'TRIM_MOVE_SENT', 'TRIM_SETTLED', 'TRIM_COMPLETE_SENT']
    assert [cmd for cmd in firmware.commands if cmd[2] != QUERY] == [
        (2, 1, MOVE, -31, 9), (2, 2, COMPLETE, 0, 0),
    ]
