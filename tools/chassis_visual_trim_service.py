"""Standalone KEY visual trim for the STM32 0x33 / 0x84 protocol."""

import argparse
import fcntl
import json
import logging
from logging.handlers import RotatingFileHandler
import math
from pathlib import Path
import secrets
import struct
import time

from pi_vision import electrical_protocol as protocol
from tools.chassis_button_service import WireLog, atomic_json
from tools.chassis_finetune import ChassisFineTuner, VISUAL_STATIONS, _http_get_json
from tools.electrical_route_test import checked_port


TRIM_COMMAND, TRIM_STATUS = 0x33, 0x84
QUERY, MOVE, COMPLETE = 0, 1, 2
STATES = ('IDLE', 'WAIT_VISION', 'MOVING', 'SETTLED', 'DONE', 'FAULT')
REASONS = ('NONE', 'STOP', 'WATCHDOG', 'CHASSIS', 'IMU', 'ARM', 'RANGE', 'SESSION_LIMIT')
CONTROLLER_POLL_S = .25
VISION_POLL_S = .08


def decode_trim_status(body):
    session, command, state, reason, tick = struct.unpack('<IIBBI', body)
    if state >= len(STATES) or reason >= len(REASONS) or (state != 0 and not session):
        raise ValueError('invalid TRIM_STATUS')
    return dict(session_id=session, command_id=command, state=STATES[state], reason=REASONS[reason], tick_ms=tick)


class TrimRejected(RuntimeError):
    def __init__(self, code, report):
        self.code = code
        label = protocol.RESULTS[code] if code < len(protocol.RESULTS) else str(code)
        reason = report['reason'] if report else 'unreported'
        super().__init__(f'TRIM_COMMAND {label} ({reason})')


class TrimLink:
    def __init__(self, transport, *, clock=time.monotonic):
        self.transport = transport
        self.clock = clock
        self.decoder = protocol.Decoder(clock)
        self.sequence = secrets.randbelow(65536)

    def request(self, op, session=0, command=0, dx=0, dy=0):
        self.sequence = (self.sequence + 1) & 0xffff
        body = struct.pack('<IIBii', session, command, op, dx, dy)
        wire = protocol.frame(TRIM_COMMAND, self.sequence, body)
        if self.transport.write(wire) != len(wire):
            raise OSError('short trim UART write')
        deadline = self.clock() + .45
        report = None
        acknowledged = False
        while self.clock() < deadline:
            for kind, sequence, payload in self.decoder.feed(self.transport.read(4096)):
                if sequence != self.sequence:
                    continue
                if kind == TRIM_STATUS:
                    candidate = decode_trim_status(payload)
                    if not session or candidate['session_id'] == session:
                        report = candidate
                elif kind == protocol.ACK:
                    ack = protocol.status_payload(payload)
                    if ack['request'] != TRIM_COMMAND:
                        continue
                    if ack['code']:
                        raise TrimRejected(ack['code'], report)
                    acknowledged = True
            if acknowledged and (op != QUERY or report is not None):
                return report
        raise TimeoutError('TRIM_COMMAND reply missing')


def run_trim_session(link, tuner, work_id, session, emit, *, clock=time.monotonic, sleep=time.sleep):
    session_id = session['session_id']
    observe = dict(work_id=work_id, observe_since=clock(), visual_samples=[], last_vision_seq=None)
    pending = None
    attempts = 0
    next_query = 0.0
    status = session
    emit('TRIM_RUNNING', trim_session=session_id)
    while True:
        cycle_started = clock()
        if cycle_started >= next_query:
            status = link.request(QUERY, session_id)
            next_query = cycle_started + CONTROLLER_POLL_S
        now = clock()
        if status['state'] == 'FAULT':
            raise RuntimeError(f"STM32 trim fault: {status['reason']}")
        if pending is not None:
            command, op, sent_at = pending
            completed = 'DONE' if op == COMPLETE else 'SETTLED'
            if status['state'] == completed and status['command_id'] == command:
                if op == COMPLETE:
                    return status
                emit('TRIM_SETTLED', **status)
                pending = None
                observe.update(observe_since=now + tuner.settle_after_move_s,
                               visual_samples=[], last_vision_seq=None)
            elif now - sent_at > (2.0 if op == COMPLETE else tuner.move_timeout_s):
                raise TimeoutError(f'trim command {command} did not reach {completed}')
        elif status['state'] in ('WAIT_VISION', 'SETTLED') and now >= observe['observe_since']:
            delta, meta = tuner._compute_visual_delta(observe)
            if delta is None:
                if now - observe['observe_since'] >= tuner.observe_timeout_s:
                    raise TimeoutError(f"no stable ring observation: {meta['reason']}")
            else:
                dx, dy, _ = delta
                aligned = math.hypot(dx, dy) <= tuner.visual_tolerance_mm
                op = COMPLETE if aligned else MOVE
                if not aligned and attempts >= tuner.max_attempts:
                    raise RuntimeError(f'visual residual after {attempts} moves: ({dx:.1f}, {dy:.1f}) mm')
                command = status['command_id'] + 1
                try:
                    link.request(op, session_id, command, 0 if aligned else round(dx), 0 if aligned else round(dy))
                except TrimRejected as exc:
                    if exc.code != protocol.RESULTS.index('BUSY') or now - observe['observe_since'] >= tuner.arm_prepare_timeout_s:
                        raise
                    observe.update(visual_samples=[], last_vision_seq=None)
                else:
                    attempts += op == MOVE
                    pending = (command, op, now)
                    emit('TRIM_COMPLETE_SENT' if aligned else 'TRIM_MOVE_SENT', trim_session=session_id,
                         command_id=command, dx_mm=round(dx, 2), dy_mm=round(dy, 2), **meta)
        elif pending is None and status['state'] not in ('WAIT_VISION', 'SETTLED'):
            raise RuntimeError(f"unexpected trim state {status['state']}")
        sleep(max(0, min(cycle_started + VISION_POLL_S, next_query) - clock()))


def standby(link, tuner, work_id, emit):
    initial = link.request(QUERY)
    last_session = initial['session_id']
    last_status = initial
    emit('TRIM_READY', trim=initial, message='KEY0/KEY1 启动独立视觉微调，请按下并松开')
    while True:
        started = time.monotonic()
        status = link.request(QUERY)
        if status != last_status:
            emit('TRIM_STATUS', trim=status)
            last_status = status
        session_id = status['session_id']
        if session_id != last_session:
            last_session = session_id
            if status['state'] == 'WAIT_VISION' and not status['command_id']:
                try:
                    result = run_trim_session(link, tuner, work_id, status, emit)
                    emit('TRIM_DONE', trim=result)
                except (OSError, ValueError, RuntimeError, struct.error) as exc:
                    # No nonzero-session queries after failure. The MCU owns the watchdog and stop.
                    emit('TRIM_FAILED', trim_session=session_id, error=str(exc))
        time.sleep(max(0, CONTROLLER_POLL_S - (time.monotonic() - started)))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True, type=Path)
    parser.add_argument('--station', required=True, choices=sorted(set(VISUAL_STATIONS.values())))
    args = parser.parse_args(argv)
    config = json.loads(args.config.read_text())
    settings = dict(config['chassis_finetune'])
    settings.pop('home_lidar_template_path', None)
    url = settings.get('vision_state_url', 'http://127.0.0.1:8090/state')
    tuner = ChassisFineTuner(None, settings, fetch_vision=lambda: _http_get_json(url, timeout=.4))
    if not tuner.origin_model or tuner.resolve_visual_reference(args.station)[0] is None:
        parser.error('the selected station requires a trained model and a saved visual reference')
    work_id = next(work for work, station in VISUAL_STATIONS.items() if station == args.station)
    output = Path(config['output_root'])
    output.mkdir(parents=True, exist_ok=True)
    logger = logging.getLogger('chassis_visual_trim')
    logger.addHandler(RotatingFileHandler(output/'wire.jsonl', maxBytes=10_000_000, backupCount=3, encoding='utf-8'))
    logger.setLevel(logging.INFO)
    logger.propagate = False

    def emit(label=None, **values):
        item = dict(at=time.time(), event=label, **values) if label else dict(at=time.time(), **values)
        data = json.dumps(item, ensure_ascii=False)
        logger.info(data)
        if label is not None:
            atomic_json(output/'status.json', dict(item, state=label))
            print(data, flush=True)

    import serial
    with (output/'service.lock').open('w') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        with serial.Serial(str(checked_port(config['port'])), 115200, timeout=.025, write_timeout=.25,
                           exclusive=True) as port:
            standby(TrimLink(WireLog(port, emit)), tuner, work_id, emit)


if __name__ == '__main__':
    main()
