"""纯底盘到站微调（视觉 2 号环 + 启停区雷达点云 ICP）及全程不触发抓放动作的单元测试。"""
import json
import math
from pathlib import Path

import numpy as np

from tools.arm_ring_predict import OriginPlacementModel
from tools.chassis_finetune import (
    ChassisFineTuner,
    align_lidar_2d_icp,
    extract_center_ring_px,
    extract_lidar_xy_m,
)
from tools.electrical_route_test import run_closed_loop


def _load_model():
    return OriginPlacementModel.from_dict(
        json.loads(Path('config/arm_ring_origin_model.json').read_text(encoding='utf-8'))
    )


def test_extract_center_ring_px_prefers_ring2_then_midpoint():
    state = {'rings': [
        {'position_id': 1, 'center_x': 300.0, 'center_y': 550.0},
        {'position_id': 2, 'center_x': 680.0, 'center_y': 562.0},
        {'position_id': 3, 'center_x': 1060.0, 'center_y': 552.0},
    ]}
    px, src = extract_center_ring_px(state)
    assert src == 'position_2'
    assert px == (680.0, 562.0)

    state_no2 = {'rings': [
        {'position_id': 1, 'center_x': 300.0, 'center_y': 550.0},
        {'position_id': 3, 'center_x': 1060.0, 'center_y': 554.0},
    ]}
    px2, src2 = extract_center_ring_px(state_no2)
    assert src2 == 'midpoint_1_3'
    assert px2 == (680.0, 552.0)


def test_align_lidar_2d_icp_recovers_translation_and_yaw_with_outliers():
    # 构造接近真实 YDLIDAR 角分辨率（~1.5 cm 间距）的 L 型参考点云
    wall_x = np.column_stack([np.linspace(-0.8, 0.8, 110), np.full(110, 1.0)])
    wall_y = np.column_stack([np.full(110, 0.8), np.linspace(-0.6, 1.0, 110)])
    tpl = np.vstack([wall_x, wall_y])

    # 假设车相对理想位置偏了 ex=+55 mm, ey=-40 mm, eyaw=+4.0 deg
    # 则当前雷达扫描点 P_cur = R(-eyaw) * (P_tpl - [ex, ey])
    ex, ey, eyaw_deg = 0.055, -0.040, 4.0
    ang = math.radians(-eyaw_deg)
    rot_inv = np.array([[math.cos(ang), -math.sin(ang)], [math.sin(ang), math.cos(ang)]])
    cur = (tpl - np.array([ex, ey])) @ rot_inv.T
    # 加入 10 个动态离群杂点，验证截断 ICP 抗干扰能力
    outliers = np.array([[0.2, -0.9], [-0.5, -0.8], [0.1, 0.3], [-0.4, 0.2], [0.3, -0.4],
                         [-0.6, 0.4], [0.5, -0.6], [-0.2, -0.5], [0.4, 0.1], [-0.7, -0.2]])
    cur_noisy = np.vstack([cur, outliers])

    aligned = align_lidar_2d_icp(cur_noisy, tpl)
    assert aligned is not None
    dx_mm, dy_mm, dyaw_deg, stats = aligned
    # 底盘需要反向补偿，约 (-55, +40) 旋回车体系，偏航约 -4.0 deg
    c, s = math.cos(ang), math.sin(ang)
    exp_dx = -(c * ex - s * ey) * 1000.0
    exp_dy = -(s * ex + c * ey) * 1000.0
    assert abs(dx_mm - exp_dx) < 5.0
    assert abs(dy_mm - exp_dy) < 5.0
    assert abs(dyaw_deg - (-eyaw_deg)) < 0.8
    assert stats['inliers'] >= 150


def test_chassis_finetuner_visual_phase7_and_legacy_passthrough():
    model = _load_model()
    sent = []

    class FakeClient:
        def vision(self, route_id, point_index, work_id, *, dx_mm, dy_mm, dyaw_deg, confidence):
            sent.append((route_id, point_index, work_id, dx_mm, dy_mm, dyaw_deg, confidence))
            return {'code': 0}

    # 1. 新电控固件：先等云台 PREPARING -> WAIT_VISION，前 1 帧 no_rings 不秒跳，再 phase 4 -> 7 -> 4 复检到位
    ring_calls = [0]
    arm_state = ['PREPARING']

    class FakeArmClient(FakeClient):
        def arm_status(self):
            return {'state_name': arm_state[0]}

    def fetch_vision():
        ring_calls[0] += 1
        if ring_calls[0] == 1:
            return {'rings': []}
        if ring_calls[0] == 2:
            return {'rings': [{'position_id': 2, 'center_x': 740.0, 'center_y': 500.0}]}
        return {'rings': [{'position_id': 2, 'center_x': 685.0, 'center_y': 560.0}]}

    now = [100.0]
    tuner = ChassisFineTuner(
        FakeArmClient(),
        {'reference_ring2_px': [685.0, 560.0], 'visual_tolerance_mm': 6.0,
         'observe_timeout_s': 3.0, 'settle_after_move_s': 0.5},
        fetch_vision=fetch_vision, origin_model=model, clock=lambda: now[0],
    )
    status = {'route_id': 9, 'point_index': 4, 'work_id': 103, 'state': 3, 'phase': 4}
    assert tuner.handles(103) is True
    assert tuner.handles(102) is False
    tuner.start(status)
    # 云台尚在 PREPARING，不读视觉也不发送
    assert tuner.poll(status) is None
    assert ring_calls[0] == 0 and len(sent) == 0
    # 云台回到 WAIT_VISION，第 1 帧空图不秒跳
    arm_state[0] = 'WAIT_VISION'
    now[0] += 0.3
    assert tuner.poll(status) is None
    assert ring_calls[0] == 1 and len(sent) == 0
    # 第 2 帧识别到 2 号环，发出微调 (confidence=800)
    now[0] += 0.3
    assert tuner.poll(status) is None
    assert len(sent) == 1 and sent[0][2] == 103 and sent[0][6] == 800
    assert abs(sent[0][3]) > 5 or abs(sent[0][4]) > 5

    # 电控进入 phase=7 执行微调
    now[0] += 0.2
    assert tuner.poll(dict(status, phase=7)) is None
    # 电控回到 phase=4，先等待 settle_after_move_s=0.5s
    now[0] += 0.5
    assert tuner.poll(dict(status, phase=4)) is None
    # 稳定后二次复检已在容差内 -> 发 (0,0,0,1000) 并返回 aligned
    now[0] += 0.6
    done = tuner.poll(dict(status, phase=4))
    assert done is not None and done['status'] == 'aligned'
    assert sent[-1][3:7] == (0.0, 0.0, 0.0, 1000)

    # 2. 旧电控固件：发 TYPE_VISION 后一直保持 phase=4 -> 超 legacy_grace_s 平滑放行
    sent.clear()
    ring_calls[0] = 0
    tuner2 = ChassisFineTuner(
        FakeClient(),
        {'reference_ring2_px': [685.0, 560.0], 'legacy_grace_s': 0.4},
        fetch_vision=lambda: {'rings': [{'position_id': 2, 'center_x': 740.0, 'center_y': 500.0}]},
        origin_model=model, clock=lambda: now[0],
    )
    tuner2.start(status)
    assert tuner2.poll(status) is None
    now[0] += 0.5
    done2 = tuner2.poll(status)
    assert done2 is not None and done2['status'] == 'legacy_firmware_passthrough'


def test_run_closed_loop_with_finetuner_never_triggers_arm_grasp_or_place():
    """验证底盘全程测试接入 fine_tuner 后，到站微调并跑完全程，绝不发任何云台抓放指令。"""
    model = _load_model()
    wall_x = np.column_stack([np.linspace(-0.8, 0.8, 50), np.full(50, 1.0)])
    wall_y = np.column_stack([np.full(50, 0.8), np.linspace(-0.6, 1.0, 50)])
    home_tpl = np.vstack([wall_x, wall_y])

    route = {
        'test_mode': 'chassis_route_dry_work',
        'route_id': 20261204,
        'start_zone': 1,
        'work_heading_mode_enabled': False,
        'initial_pose': {'x_mm': 150, 'y_mm': 150, 'yaw_deg': 90},
        'points': [
            {'x_mm': 1200, 'y_mm': 2047, 'yaw_deg': 90, 'move_rpm': 80, 'turn_rpm': 15, 'work_id': 103, 'flags': 1},
        ],
        'segments': [
            {'segment': 1, 'work_id': 103, 'point_index': 0, 'first_point_index': 0, 'last_point_index': 0},
        ],
    }

    class FakeRouteClient:
        def __init__(self):
            self.tick = 100
            self.state = 0
            self.phase = 0
            self.point_index = 0
            self.x_mm = 1225  # 故意偏 25mm（超出旧 8mm 容差，但在微调 150mm 范围内）
            self.y_mm = 2047
            self.vision_calls = []
            self.arm_calls = []
            self.finetune_ticks = 0

        def status(self):
            self.tick += 50
            if self.state == 3 and self.phase == 7:
                self.finetune_ticks += 1
                if self.finetune_ticks >= 2:
                    self.phase = 4
                    self.x_mm = 1200
            return {
                'route_id': route['route_id'] if self.state != 0 else 0,
                'state': self.state, 'phase': self.phase,
                'point_index': self.point_index, 'point_count': 1, 'work_id': 103 if self.state == 3 else 0,
                'fault': 0, 'chassis_fault': 0, 'tick': self.tick,
                'x_mm': self.x_mm, 'y_mm': self.y_mm, 'yaw_deg': 90.0,
            }

        def upload(self, r, test_only=True, start_request_id=None):
            self.state = 1
            return {'state': 1, 'route_id': r['route_id'], 'point_count': len(r['points'])}

        def start(self, rid):
            self.state = 3
            self.phase = 4
            return {'state': 3, 'route_id': rid}

        def vision(self, rid, pidx, wid, *, dx_mm, dy_mm, dyaw_deg, confidence):
            self.vision_calls.append((wid, dx_mm, dy_mm, confidence))
            if dx_mm != 0 or dy_mm != 0:
                self.phase = 7
                self.finetune_ticks = 0
            return {'code': 0}

        def work_done(self, rid, pidx, success=True):
            self.state = 4
            self.phase = 0
            self.point_index = pidx + 1
            return {
                'request': 0x13, 'code': 0, 'route_id': rid,
                'point_index': self.point_index, 'state': 4, 'fault': 0, 'chassis_fault': 0,
            }

        def stop(self, rid):
            self.state = 5

    client = FakeRouteClient()
    vision_step = [0]

    def fetch_vision():
        vision_step[0] += 1
        if vision_step[0] == 1:
            return {'rings': [{'position_id': 2, 'center_x': 735.0, 'center_y': 510.0}]}
        return {'rings': [{'position_id': 2, 'center_x': 685.0, 'center_y': 560.0}]}

    now = [100.0]

    def fake_clock():
        now[0] += 0.25
        return now[0]

    tuner = ChassisFineTuner(
        client, {'reference_ring2_px': [685.0, 560.0]},
        start_zone=1, fetch_vision=fetch_vision, origin_model=model,
        home_templates={1: home_tpl}, clock=fake_clock,
    )
    log = []
    res = run_closed_loop(
        client, route, station_dwell_s=0.5, poll_s=0.05, timeout_s=30.0,
        log=log, clock=fake_clock, sleep=lambda _: None,
        arm_work=None, fine_tuner=tuner,
    )
    assert res['result'] == 'done', res.get('error')
    assert res['test_stations_completed'] == 1
    assert len(client.vision_calls) == 2
    assert len(client.arm_calls) == 0
    assert any(item.get('action') == 'chassis_finetune_complete' for item in log)
