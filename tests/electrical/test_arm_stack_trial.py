"""暂存区第二轮 6 色同色码垛单元测试（离线可跑，无需树莓派或硬件）。"""
import json
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from tools.arm_ring_predict import OriginPlacementModel
from tools.arm_stack_trial import (
    DEFAULT_STACK_Z_CDEG,
    StackBaseDetector,
    StackObserver,
    StackTrial,
    parse_stack_colors,
)


def _make_six_color_scene():
    """构造 1280x720 模拟暂存区场景：白底 + 黑色同心圆环 + 6 种颜色的圆台投影。"""
    img = np.full((720, 1280, 3), 240, dtype=np.uint8)
    # 画几个黑色同心圆环（线宽 3px），验证黑色圆台检测不会被印刷圆环误触发
    for cx in (220, 460, 700, 940, 1120):
        for r in (65, 76, 88):
            cv2.circle(img, (cx, 540), r, (20, 20, 20), 3)

    # 6 个颜色圆台（BGR 近似值，确保落在 DEFAULT_PROFILE 6 色区间内）
    specs = [
        (1, (220, 540), (30, 30, 220)),    # 红
        (2, (460, 540), (30, 220, 230)),   # 黄
        (3, (700, 540), (210, 60, 20)),    # 蓝
        (4, (940, 540), (40, 190, 40)),    # 绿
        (5, (340, 300), (25, 25, 25)),     # 黑
        (6, (1060, 300), (235, 215, 110)), # 浅蓝 (cyan)
    ]
    for cid, (cx, cy), bgr in specs:
        cv2.circle(img, (cx, cy), 64, bgr, -1)
    return img, {cid: pos for cid, pos, _ in specs}


def test_parse_stack_colors_accepts_3digit_and_full_task_code():
    assert parse_stack_colors(colors='321') == [3, 2, 1]
    assert parse_stack_colors(colors='516') == [5, 1, 6]
    assert parse_stack_colors(task_code='156+123+516+231') == [5, 1, 6]
    with pytest.raises(ValueError):
        parse_stack_colors(colors='112')
    with pytest.raises(ValueError):
        parse_stack_colors(colors='127')
    with pytest.raises(ValueError):
        parse_stack_colors(colors='123', task_code='156+123+516+231')


def test_stack_base_detector_detects_all_six_colors_and_ignores_black_rings():
    img, expected = _make_six_color_scene()
    detector = StackBaseDetector()
    for cid, (ex, ey) in expected.items():
        cands = detector.detect(img, requested_color=cid)
        assert len(cands) == 1, f'color {cid} expected 1 candidate, got {cands}'
        cand = cands[0]
        assert cand.color_id == cid
        assert cand.method == 'floor_base_arc'
        assert abs(cand.center_x - ex) <= 3.0
        assert abs(cand.center_y - ey) <= 3.0
        assert 55.0 <= cand.base_radius_px <= 72.0


class _FakeStackClient:
    def __init__(self):
        self.arm_generation = 0
        self.arm_events = []
        self.calls = []
        self.state = 'NEED_ORIGIN'
        self.origins_valid = False
        self.tray_count = 3
        self.pose = [0, 0, 0]
        self.route_id = 0
        self.work_id = 0
        self.command_id = 0

    def _make_arm(self):
        return {
            'route_id': self.route_id, 'point_index': 0, 'work_id': self.work_id, 'command_id': self.command_id,
            'aligned_command_id': 0, 'state': 2, 'fault': 0, 'active_axis': 255,
            'opcode': 1, 'flags': 31 if self.origins_valid else 30, 'reserved': self.tray_count,
            'z_cdeg': self.pose[0], 'yaw_cdeg': self.pose[1], 'reach_cdeg': self.pose[2],
            'target_z_cdeg': self.pose[0], 'target_yaw_cdeg': self.pose[1], 'target_reach_cdeg': self.pose[2],
            'tick': 1000, 'tray_enabled': True, 'tray_uncertain': False,
            'tray_count': self.tray_count, 'destination_slot': 0,
            'grip_done_required': True, 'state_name': self.state,
            'origins_valid': self.origins_valid, 'standalone_test_mode': True,
        }

    def arm_status(self):
        return self._make_arm()

    def status(self):
        return {'state_name': 'EMPTY', 'fault': 0, 'chassis_fault': 0}

    def arm_zero(self, command_id):
        self.calls.append(('arm_zero', command_id))
        self.state = 'READY'
        self.origins_valid = True
        self.command_id = command_id
        self.pose = [0, 0, 0]

    def arm_test_begin(self, test_id, work_id):
        self.calls.append(('arm_test_begin', work_id))
        self.route_id = test_id
        self.work_id = work_id
        self.command_id = 1
        self.state = 'WAIT_VISION'

    def arm_tray_place(self, route_id, point_index, work_id, command_id, slot, z_deg, yaw_deg, reach_deg):
        self.calls.append(('arm_tray_place', work_id, slot, round(z_deg * 100), round(yaw_deg * 100), round(reach_deg * 100)))
        self.command_id = command_id
        self.tray_count -= 1
        self.state = 'PLACED'
        # 模拟放完回原点存在小编码器偏差
        self.pose = [20, 15, 30]

    def arm_finish(self, route_id, point_index, work_id, command_id):
        self.calls.append(('arm_finish', work_id))
        self.command_id = command_id
        self.state = 'READY_LEAVE'
        self.pose = [0, 0, -19100]


class _FakeSource:
    def __init__(self, frame):
        self._frame = frame
        self._seq = 0
        self._t = 100.0

    def latest(self):
        self._seq += 1
        self._t += 0.1
        return self._seq, self._t, self._frame


def test_stack_trial_end_to_end_sequential_six_color(tmp_path):
    img, _ = _make_six_color_scene()
    detector = StackBaseDetector()
    source = _FakeSource(img)
    now = [100.0]

    def fake_clock():
        now[0] += 0.05
        return now[0]

    observer = StackObserver(source, detector, confirm_frames=3, confirm_span_s=0.15,
                             poll_sleep=0.0, clock=fake_clock, sleep=lambda _: None)
    model = OriginPlacementModel.from_dict(
        json.loads(Path('config/arm_ring_origin_model.json').read_text(encoding='utf-8'))
    )
    client = _FakeStackClient()
    calib = SimpleNamespace(max_yaw=90.0, max_reach=120.0)
    trial = StackTrial(
        client, tmp_path, calib, observer, model,
        assume_origin=True, place_z_cdeg=DEFAULT_STACK_Z_CDEG,
        clock=fake_clock, sleep=lambda _: None,
    )

    result = trial.run_stack([5, 1, 6], test_id=12345)

    assert result['mode'] == 'real_tray_stacking'
    assert result['work_id'] == 104
    assert result['color_order'] == [5, 1, 6]
    assert result['place_z_cdeg'] == -76500
    assert result['physical_place_completed'] is True
    assert [p['slot'] for p in result['positions']] == [1, 2, 3]
    assert [p['color_id'] for p in result['positions']] == [5, 1, 6]
    assert client.calls[0][0] == 'arm_zero' and client.calls[0][1] >= 1
    assert client.calls[1] == ('arm_test_begin', 104)
    place_calls = [c for c in client.calls if c[0] == 'arm_tray_place']
    assert len(place_calls) == 3
    assert [c[2] for c in place_calls] == [1, 2, 3]
    assert all(c[1] == 104 and c[3] == -76500 for c in place_calls)
    assert client.calls[-1] == ('arm_finish', 104)
    assert (tmp_path / 'stack_coordinates.csv').exists()
