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


def _ring_state(acquired_s, *rings, seq=1):
    return {
        'position_identity_enabled': True,
        'ring_observation': {'valid': True, 'source_sequence': seq,
                             'acquired_monotonic_s': acquired_s},
        'rings': [dict(position_id=number, position_status='candidate', center_x=x, center_y=y)
                  for number, x, y in rings],
    }


def test_extract_center_ring_px_requires_unique_number_2_on_new_frame():
    state = _ring_state(100.0, (1, 300.0, 550.0), (2, 680.0, 562.0), (3, 1060.0, 552.0))
    px, src = extract_center_ring_px(state, acquired_not_before_s=100.0)
    assert src == 'position_2'
    assert px == (680.0, 562.0)

    state_no2 = _ring_state(100.0, (1, 300.0, 550.0), (3, 1060.0, 554.0))
    assert extract_center_ring_px(state_no2, acquired_not_before_s=100.0) == ((680.0, 552.0), 'midpoint_1_3')
    duplicate = _ring_state(100.0, (2, 680.0, 562.0), (2, 700.0, 563.0))
    assert extract_center_ring_px(duplicate, acquired_not_before_s=100.0) == (None, 'position_2_ambiguous')
    assert extract_center_ring_px(state, acquired_not_before_s=101.0) == (None, 'ring_frame_not_fresh')

    # 模拟暂存区实拍：数字 unreadable 且停偏仅见 2 个相邻圆环 (512, 470) 与 (890, 473)
    state_two_unreadable = {
        'position_identity_enabled': True,
        'ring_observation': {'valid': True, 'source_sequence': 19, 'acquired_monotonic_s': 100.0},
        'rings': [
            {'position_id': None, 'position_status': 'unreadable', 'center_x': 512.0, 'center_y': 470.0},
            {'position_id': None, 'position_status': 'unreadable', 'center_x': 890.0, 'center_y': 473.0},
        ],
    }
    assert extract_center_ring_px(state_two_unreadable, acquired_not_before_s=100.0) == ((512.0, 470.0), 'nearest_center_of_two')
    assert extract_center_ring_px(state_two_unreadable, acquired_not_before_s=100.0,
                                  require_position_id=True) == (None, 'position_2_missing')
    disabled = dict(state, ring_observation={'status': 'disabled', 'valid': False})
    assert extract_center_ring_px(disabled, acquired_not_before_s=100.0) == (None, 'ring_observation_disabled')


def test_camera_center_can_finish_without_reanchoring_odometry():
    class NoVisionCommand:
        def vision(self, *args, **kwargs):
            raise AssertionError('camera-center verification must not reanchor map position')

    tuner = ChassisFineTuner(
        NoVisionCommand(), {'reference_ring2_px': [640, 360], 'visual_confirm_frames': 1,
                            'visual_reset_odometry': False}, origin_model=_load_model(),
        fetch_vision=lambda: _ring_state(100.0, (2, 640, 360)), clock=lambda: 100.0)
    status = dict(route_id=9, point_index=4, work_id=103, state=3, phase=4)
    tuner.start(status)
    result = tuner.poll(status)
    assert result['status'] == 'aligned'
    assert result['history'][0]['action'] == 'aligned_without_odom_reset'


def test_station_reference_can_use_either_outer_ring_and_prefers_ring_two(tmp_path):
    model = _load_model()
    reference = dict(resolution=[1280, 720], camera_source=model.camera_source,
                     rings_px={'1': [297.74, 516.95], '2': [672.12, 511.39], '3': [1054.10, 504.39]})
    path = tmp_path / 'reference.json'
    path.write_text(json.dumps(dict(schema_version=1, stations={'storage': reference})), encoding='utf-8')
    settings = dict(visual_reference_path=str(path), visual_confirm_frames=1, max_step_mm=1,
                    visual_reset_odometry=False)
    sent = []

    class Client:
        def vision(self, *args, **kwargs):
            sent.append(kwargs)

    def frame(*rings):
        return dict(_ring_state(100.0, *rings), camera_source=model.camera_source,
                    preview=dict(source_width=1280, source_height=720))

    tuner = ChassisFineTuner(Client(), settings, origin_model=model, clock=lambda: 100.0)
    status = dict(route_id=9, point_index=6, work_id=104, state=3, phase=4)
    for number in (1, 3):
        x, y = reference['rings_px'][str(number)]
        tuner.fetch_vision = lambda: frame((number, x, y))
        tuner.start(status)
        result = tuner.poll(status)
        assert result['status'] == 'aligned'
        assert result['history'][0]['meta']['ring_source'] == f'position_{number}'

    tuner.fetch_vision = lambda: frame((1, 297.74, 460.0), (2, 672.12, 511.39), (3, 1054.10, 480.0))
    tuner.start(status)
    result = tuner.poll(status)
    assert result['status'] == 'aligned'
    assert result['history'][0]['meta']['ring_source'] == 'position_2'
    assert not sent

    tuner.fetch_vision = lambda: frame((1, 297.74, 516.95), (1, 320.0, 516.95))
    tuner.start(status)
    assert tuner._compute_visual_delta(dict(tuner._active, observe_since=100.0))[1]['reason'] == 'no_unique_numbered_ring'

    # 显式配置后，103/106 可共用 storage 的 1/2/3 号环基准。
    tuner.visual_reference_fallbacks = {'rough': 'storage'}
    for work_id, ring_num in ((103, 1), (106, 3)):
        x, y = reference['rings_px'][str(ring_num)]
        tuner.fetch_vision = lambda x=x, y=y, ring_num=ring_num: frame((ring_num, x, y))
        station = dict(status, work_id=work_id)
        tuner.start(station)
        result = tuner.poll(station)
        assert result['status'] == 'aligned'
        assert result['history'][0]['meta']['ring_source'] == f'position_{ring_num}'
        assert result['history'][0]['meta']['reference_station'] == 'storage'
    assert tuner.handles(107)
    tuner.start(dict(status, work_id=107))
    assert tuner.poll(dict(status, work_id=107))['status'] == 'skipped_no_task_code'

    # 显式关闭 visual_reference_fallbacks 时仍返回 visual_reference_missing，并支持 legacy_visual_works 兼容
    strict_tuner = ChassisFineTuner(Client(), dict(settings, visual_reference_fallbacks={}),
                                    origin_model=model, clock=lambda: 100.0)
    strict_tuner.fetch_vision = lambda: frame((2, 672.12, 511.39))
    strict_tuner.start(dict(status, work_id=103))
    assert strict_tuner._compute_visual_delta(dict(strict_tuner._active, observe_since=100.0))[1]['reason'] == 'visual_reference_missing'

    route_tuner = ChassisFineTuner(Client(), dict(settings, visual_reference_fallbacks={},
                                                 legacy_visual_works=[103, 106],
                                                 reference_ring2_px=[640, 360]),
                                  origin_model=model, clock=lambda: 100.0)
    route_tuner.fetch_vision = lambda: frame((2, 640, 360))
    for work_id in (103, 106):
        station = dict(status, work_id=work_id)
        route_tuner.start(station)
        assert route_tuner.poll(station)['status'] == 'aligned'
    assert not sent

    tuner.fetch_vision = lambda: frame((3, 1054.10, 660.0))
    tuner.start(status)
    assert tuner.poll(status) is None
    assert len(sent) == 1 and abs(sent[0]['dy_mm']) > settings['max_step_mm']
    assert sent[0]['dyaw_deg'] == 0.0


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


def test_chassis_finetuner_visual_phase7_multiframe_median_and_right_arm_mapping():
    model = _load_model()
    sent = []

    class FakeClient:
        def vision(self, route_id, point_index, work_id, *, dx_mm, dy_mm, dyaw_deg, confidence):
            sent.append((route_id, point_index, work_id, dx_mm, dy_mm, dyaw_deg, confidence))
            return {'code': 0}

    # 1. 新电控固件：先等云台 PREPARING -> WAIT_VISION，连续 3 帧中值确认后再发微调，
    # 且默认右侧云台映射下 [511, 470] 相对 [685, 560] 应解出 dx≈+72mm(前进), dy≈-36mm(右移)
    ring_calls = [0]
    arm_state = ['PREPARING']

    class FakeArmClient(FakeClient):
        def arm_status(self):
            return {'state_name': arm_state[0]}

    def fetch_vision():
        ring_calls[0] += 1
        c = ring_calls[0]
        if c == 1:
            return _ring_state(now[0], seq=c)
        if c in (2, 3, 4):
            pts = {2: (510.0, 471.0), 3: (511.0, 470.0), 4: (512.0, 469.0)}[c]
            return _ring_state(now[0], (2, pts[0], pts[1]), seq=c)
        return _ring_state(now[0], (2, 685.0, 560.0), seq=c)

    now = [100.0]
    tuner = ChassisFineTuner(
        FakeArmClient(),
        {'reference_ring2_px': [685.0, 560.0], 'visual_tolerance_mm': 6.0,
         'observe_timeout_s': 3.0, 'settle_after_move_s': 0.5,
         'visual_confirm_frames': 3, 'visual_coarse_confirm_frames': 3,
         'visual_confirm_span_s': 0.1},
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
    now[0] += 0.1
    assert tuner.poll(status) is None
    assert ring_calls[0] == 1 and len(sent) == 0
    # 连续 3 帧不同 seq 才确认中值 (511, 470) 并发送微调
    now[0] += 0.1
    assert tuner.poll(status) is None and len(sent) == 0
    now[0] += 0.1
    assert tuner.poll(status) is None and len(sent) == 0
    now[0] += 0.1
    assert tuner.poll(status) is None
    assert len(sent) == 1 and sent[0][2] == 103 and sent[0][6] == 800
    assert 65 <= sent[0][3] <= 78 and -42 <= sent[0][4] <= -30

    # 电控进入 phase=7 执行微调
    now[0] += 0.2
    assert tuner.poll(dict(status, phase=7)) is None
    # 电控回到 phase=4，先等待 settle_after_move_s=0.5s
    now[0] += 0.5
    assert tuner.poll(dict(status, phase=4)) is None
    # 稳定后连续 3 帧复检已在容差内 -> 发 (0,0,0,1000) 并返回 aligned
    now[0] += 0.6
    assert tuner.poll(dict(status, phase=4)) is None
    now[0] += 0.1
    assert tuner.poll(dict(status, phase=4)) is None
    now[0] += 0.1
    done = tuner.poll(dict(status, phase=4))
    assert done is not None and done['status'] == 'aligned'
    assert sent[-1][3:7] == (0.0, 0.0, 0.0, 1000)

    # 2. 旧电控固件：发 TYPE_VISION 后一直保持 phase=4 -> 超 legacy_grace_s 平滑放行
    sent.clear()
    seq2 = [0]

    def fetch_legacy():
        seq2[0] += 1
        return _ring_state(now[0], (2, 740.0, 500.0), seq=seq2[0])

    tuner2 = ChassisFineTuner(
        FakeClient(),
        {'reference_ring2_px': [685.0, 560.0], 'legacy_grace_s': 0.4, 'visual_confirm_frames': 1},
        fetch_vision=fetch_legacy,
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
        if vision_step[0] <= 3:
            return _ring_state(now[0], (2, 735.0, 510.0), seq=vision_step[0])
        return _ring_state(now[0], (2, 685.0, 560.0), seq=vision_step[0])

    now = [100.0]

    def fake_clock():
        now[0] += 0.25
        return now[0]

    tuner = ChassisFineTuner(
        client, {'reference_ring2_px': [685.0, 560.0], 'visual_confirm_frames': 3},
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


def test_placement_rings_partial_arcs_fit_on_all_four_borders_only_when_enabled():
    import cv2
    from pi_vision.placement_rings import PlacementRings

    w, h = 1280, 720
    radii = (55, 75, 95, 118, 140)
    strict = PlacementRings((w, h), allow_clipped_arcs=False)
    partial = PlacementRings((w, h), allow_clipped_arcs=True)

    # 覆盖上、下、左、右四条边缘截断（甚至圆心略在画面外）
    border_cases = [
        ('top', 640, -10),
        ('bottom', 640, h + 10),
        ('left', -10, 360),
        ('right', w + 10, 360),
    ]
    for side, cx, cy in border_cases:
        img = np.full((h, w, 3), 235, dtype=np.uint8)
        for r in radii:
            cv2.circle(img, (cx, cy), r, (25, 25, 25), 3, lineType=cv2.LINE_AA)
        # 严格模式（云台抓放默认）保持拒绝残缺环
        assert strict.detect(img) == [], f'strict mode should reject {side}-clipped ring'
        # 底盘微调放宽模式应恢复真实圆心
        detected = partial.detect(img)
        assert len(detected) == 1, f'partial mode missed {side}-clipped ring'
        ring = detected[0]
        assert ring.center_method == 'partial_concentric_arc_fit'
        assert math.hypot(ring.center_x - cx, ring.center_y - cy) < 5.0, (side, ring)

    # 干扰校验：边缘直线/矩形不应被误检为残缺圆环
    clutter = np.full((h, w, 3), 235, dtype=np.uint8)
    cv2.rectangle(clutter, (100, 0), (500, 120), (20, 20, 20), 3)
    cv2.line(clutter, (0, 80), (w - 1, 80), (20, 20, 20), 3)
    assert partial.detect(clutter) == []


def test_chassis_finetuner_adjusts_from_numbered_partial_ring():
    model = _load_model()
    sent = []

    class FakeClient:
        def vision(self, route_id, point_index, work_id, *, dx_mm, dy_mm, dyaw_deg, confidence):
            sent.append((dx_mm, dy_mm, dyaw_deg, confidence))
            return {'code': 0}

    # 第 1 次读到上边缘的残缺 2 号环 -> 以同编号环的目标计算修正；
    # 第 2 次拉进画面但仍偏 -> 继续微调；
    # 第 3 次完整读出 2 号环且在容差内 -> 成功对齐并清零里程计。
    frames = [
        {
            'position_identity_enabled': True,
            'ring_observation': {'valid': True, 'source_sequence': 1, 'acquired_monotonic_s': 100.0},
            'rings': [{
                'position_id': 2, 'position_status': 'candidate',
                'center_x': 685.0, 'center_y': 15.0, 'center_method': 'partial_concentric_arc_fit',
            }],
        },
        _ring_state(102.0, (2, 685.0, 420.0), seq=2),
        _ring_state(104.0, (2, 685.0, 560.0), seq=3),
    ]
    idx = [0]
    now = [100.0]

    def fetch():
        item = frames[min(idx[0], len(frames) - 1)]
        return item

    tuner = ChassisFineTuner(
        FakeClient(),
        {'reference_ring2_px': [685.0, 560.0], 'visual_confirm_frames': 1, 'settle_after_move_s': 0.1},
        fetch_vision=fetch, origin_model=model, clock=lambda: now[0],
    )
    assert tuner.max_attempts == 3
    status = {'route_id': 9, 'point_index': 4, 'work_id': 103, 'state': 3, 'phase': 4}
    tuner.start(status)

    # Attempt 1: 已确认编号的残缺圆环触发第一次微调
    assert tuner.poll(status) is None
    assert len(sent) == 1 and sent[0][3] == 800
    assert tuner._active['history'][-1]['meta']['ring_source'] == 'position_2'

    # 模拟电控走完 phase=7 -> phase=4
    now[0] = 101.0
    assert tuner.poll(dict(status, phase=7)) is None
    now[0] = 101.5
    assert tuner.poll(dict(status, phase=4)) is None
    now[0] = 102.0
    idx[0] = 1

    # Attempt 2: 拉回画面后继续微调
    assert tuner.poll(status) is None
    assert len(sent) == 2 and sent[1][3] == 800

    now[0] = 103.0
    assert tuner.poll(dict(status, phase=7)) is None
    now[0] = 103.5
    assert tuner.poll(dict(status, phase=4)) is None
    now[0] = 104.0
    idx[0] = 2

    # Attempt 3: 读到完整 2 号环并在容差内 -> 对齐完成
    result = tuner.poll(status)
    assert result is not None and result['status'] == 'aligned'
    assert result['attempts'] == 2
    assert sent[-1] == (0.0, 0.0, 0.0, 1000)

    # 缺少三环标定时，无编号残弧不能判定对齐或发位移。
    sent.clear()
    tuner2 = ChassisFineTuner(
        FakeClient(),
        {'reference_ring2_px': [685.0, 560.0], 'visual_confirm_frames': 1, 'observe_timeout_s': 0},
        fetch_vision=lambda: {
            'position_identity_enabled': True,
            'ring_observation': {'valid': True, 'source_sequence': 9, 'acquired_monotonic_s': 100.0},
            'rings': [{
                'position_id': None, 'position_status': 'unreadable',
                'center_x': 685.0, 'center_y': 560.0, 'center_method': 'partial_concentric_arc_fit',
            }],
        },
        origin_model=model, clock=lambda: 100.0,
    )
    tuner2.start(status)
    res2 = tuner2.poll(status)
    assert res2 is not None and res2['status'] == 'skipped_no_observation'
    assert res2['meta']['reason'] == 'position_2_missing'
    assert sent == []
    # 显式关闭 allow_partial_rings=False 时，无编号残弧保持拒动。
    tuner_strict = ChassisFineTuner(
        FakeClient(),
        {'reference_ring2_px': [685.0, 560.0], 'visual_confirm_frames': 1,
         'observe_timeout_s': 0, 'allow_partial_rings': False},
        fetch_vision=tuner2.fetch_vision,
        origin_model=model, clock=lambda: 100.0,
    )
    tuner_strict.start(status)
    res_strict = tuner_strict.poll(status)
    assert res_strict is not None and res_strict['status'] == 'skipped_no_observation'
    assert res_strict['meta']['reason'] == 'position_2_missing'
    assert sent == []


def test_station_reference_requires_a_matching_layout_for_unnumbered_partial_rings(tmp_path):
    model = _load_model()
    reference = dict(resolution=[1280, 720], camera_source=model.camera_source,
                     rings_px={'1': [297.74, 516.95], '2': [672.12, 511.39], '3': [1054.10, 504.39]})
    path = tmp_path / 'reference.json'
    path.write_text(json.dumps(dict(schema_version=1, stations={'storage': reference})), encoding='utf-8')
    sent = []

    class Client:
        def vision(self, route_id, point_index, work_id, *, dx_mm, dy_mm, dyaw_deg, confidence):
            sent.append((work_id, dx_mm, dy_mm, confidence))
            return {'code': 0}

    def make_unnumbered_frame(*coords, seq=1):
        return {
            'position_identity_enabled': True,
            'camera_source': model.camera_source,
            'preview': {'source_width': 1280, 'source_height': 720},
            'ring_observation': {'valid': True, 'source_sequence': seq, 'acquired_monotonic_s': 100.0},
            'rings': [
                {'position_id': None, 'position_status': 'unreadable',
                 'center_x': cx, 'center_y': cy, 'center_method': 'partial_concentric_arc_fit'}
                for cx, cy in coords
            ],
        }

    tuner = ChassisFineTuner(
        Client(),
        {'visual_reference_path': str(path), 'visual_confirm_frames': 1, 'observe_timeout_s': 0,
         'visual_reference_fallbacks': {'rough': 'storage'}},
        origin_model=model, clock=lambda: 100.0,
    )
    assert tuner.resolve_visual_reference('rough')[1] == 'storage'

    for work_id, points, reason in (
        (103, [(672.0, 20.0)], 'no_unique_numbered_ring'),
        (104, [(310.0, 480.0), (685.0, 475.0)], 'no_unique_numbered_ring'),
        (106, [(145.2, 677.4), (556.1, 686.9), (892.0, 660.6)], 'ring_layout_mismatch'),
    ):
        status = dict(route_id=9, point_index=4, work_id=work_id, state=3, phase=4)
        tuner.fetch_vision = lambda: make_unnumbered_frame(*points)
        tuner.start(status)
        result = tuner.poll(status)
        assert result['status'] == 'skipped_no_observation'
        assert result['meta']['reason'] == reason
    assert sent == []

    # 上一轮实车粗加工的拟合圆心。任意一只读到标签都可直接定位；三只都没标签时可核对布局。
    points = [(145.24, 674.63), (512.36, 674.08), (891.92, 659.78)]
    for work_id in (103, 104, 106):
        status = dict(route_id=9, point_index=4, work_id=work_id, state=3, phase=4)
        tuner.fetch_vision = lambda: make_unnumbered_frame(*points[::-1])
        tuner.start(status)
        assert tuner.poll(status) is None
        assert sent[-1][0] == work_id and sent[-1][3] == 800
        meta = tuner._active['history'][-1]['meta']
        assert meta['ring_source'] == 'partial_three_ring_geometry'
        assert meta['reference_station'] == 'storage'


def test_chassis_finetuner_stops_early_on_stalled_axis_and_supports_opt_in_ref_odom_reset(tmp_path):
    model = _load_model()
    reference = dict(resolution=[1280, 720], camera_source=model.camera_source,
                     rings_px={'1': [297.74, 516.95], '2': [672.12, 511.39], '3': [1054.10, 504.39]})
    path = tmp_path / 'reference.json'
    path.write_text(json.dumps(dict(schema_version=1, stations={'storage': reference})), encoding='utf-8')
    sent = []

    class Client:
        def vision(self, route_id, point_index, work_id, *, dx_mm, dy_mm, dyaw_deg, confidence):
            sent.append((work_id, dx_mm, dy_mm, confidence))
            return {'code': 0}

    def make_frame(px, py, seq):
        return dict(
            _ring_state(now[0], (2, px, py), seq=seq),
            camera_source=model.camera_source,
            preview=dict(source_width=1280, source_height=720),
        )

    # 1. 复现 106 顶到电控 X 轴限幅：下发 ~51mm 后 X 轴几乎未动，Y 轴已收敛 -> 立即报 controller_axis_stalled
    now = [100.0]
    frames = [(548.0, 539.0, 1), (546.5, 514.0, 2)]
    idx = [0]
    tuner = ChassisFineTuner(
        Client(),
        {'visual_reference_path': str(path), 'visual_reference_fallbacks': {'rough': 'storage'},
         'visual_confirm_frames': 1, 'visual_tolerance_mm': 3.5, 'max_attempts': 3,
         'settle_after_move_s': 0.1},
        fetch_vision=lambda: make_frame(*frames[idx[0]]),
        origin_model=model, clock=lambda: now[0],
    )
    status = dict(route_id=9, point_index=9, work_id=106, state=3, phase=4)
    tuner.start(status)
    assert tuner.poll(status) is None
    assert len(sent) == 1 and sent[0][3] == 800
    now[0] = 101.0
    assert tuner.poll(dict(status, phase=7)) is None
    now[0] = 101.5
    assert tuner.poll(dict(status, phase=4)) is None
    now[0] = 102.0
    idx[0] = 1
    res = tuner.poll(status)
    assert res is not None and res['status'] == 'controller_axis_stalled'
    assert res['attempts'] == 1
    assert res['meta']['stalled_axes'] == ['x']
    assert len(sent) == 1

    # 2. 开启 visual_reset_odometry=True 时，启用分站基准后唯一编号环对齐也会发 confidence=1000 回锚
    sent.clear()
    tuner_reset = ChassisFineTuner(
        Client(),
        {'visual_reference_path': str(path), 'visual_confirm_frames': 1,
         'visual_reset_odometry': True},
        fetch_vision=lambda: make_frame(672.12, 511.39, 10),
        origin_model=model, clock=lambda: 100.0,
    )
    status_104 = dict(route_id=9, point_index=6, work_id=104, state=3, phase=4)
    tuner_reset.start(status_104)
    res_reset = tuner_reset.poll(status_104)
    assert res_reset['status'] == 'aligned'
    assert res_reset['history'][0]['action'] == 'reset_odom_only'
    assert sent == [(104, 0.0, 0.0, 1000)]


def test_stack_107_uses_qr_task_code_top_face_rim_hint_and_2_1_3_fallback(tmp_path):
    """验证 107 按前两组任务码定位 2→1→3 号环物料圆顶、残弧提示拉回及无任务码跳过。"""
    from tools.chassis_finetune import stack_target_colors_from_task

    qr = {'confirmed': True, 'route_id': 9, 'raw': '123+312+321+213'}
    assert stack_target_colors_from_task(qr, route_id=9) == [(2, 3), (1, 2), (3, 1)]
    assert stack_target_colors_from_task(None, route_id=9) is None
    assert stack_target_colors_from_task({'confirmed': False, 'raw': '123+312+321+213'}) is None

    model = _load_model()
    reference = dict(resolution=[1280, 720], camera_source=model.camera_source,
                     rings_px={'1': [297.74, 516.95], '2': [672.12, 511.39], '3': [1054.10, 504.39]})
    path = tmp_path / 'reference.json'
    path.write_text(json.dumps(dict(schema_version=1, stations={'storage': reference})), encoding='utf-8')

    sent = []
    selected_colors = []
    active_color = [None]

    class Client:
        def vision(self, route_id, point_index, work_id, *, dx_mm, dy_mm, dyaw_deg, confidence):
            sent.append((work_id, dx_mm, dy_mm, confidence))
            return {'code': 0}

    def select_color(color_id):
        selected_colors.append(color_id)
        active_color[0] = color_id
        return {'ok': True}

    def mat_state(acquired_s, seq, *, materials=(), hint=None, status='no_target'):
        return {
            'camera_source': model.camera_source,
            'preview': {'source_width': 1280, 'source_height': 720},
            'material_search_color': active_color[0],
            'material_localization_status': status,
            'material_observation': {'valid': True, 'status': 'ok', 'source_sequence': seq,
                                     'acquired_monotonic_s': acquired_s},
            'materials': list(materials),
            'material_view_hint': hint,
        }

    # 1. 残弧提示 (material_view_hint) 拉回 -> 完整圆顶 (top_face_ellipse_center) 收敛并回锚
    now = [100.0]
    seq = [0]
    phase_step = [0]

    def fetch_rim_then_top():
        seq[0] += 1
        if phase_step[0] == 0:
            return mat_state(
                now[0], seq[0],
                hint={'color_id': 3, 'source_sequence': seq[0], 'pixel': [672.12, 120.0]},
                status='clipped_region_no_complete_rim',
            )
        return mat_state(
            now[0], seq[0],
            materials=[{'color_id': 3, 'point_kind': 'top_face_ellipse_center',
                        'center_x': 672.12, 'center_y': 511.39}],
            status='ok',
        )

    tuner = ChassisFineTuner(
        Client(),
        {'visual_reference_path': str(path), 'visual_confirm_frames': 1,
         'visual_reset_odometry': True, 'settle_after_move_s': 0.1,
         'stack_color_switch_timeout_s': 1.0},
        fetch_vision=fetch_rim_then_top, select_material_color=select_color,
        origin_model=model, clock=lambda: now[0],
    )
    status_107 = dict(route_id=9, point_index=15, work_id=107, state=3, phase=4)
    tuner.start(status_107, qr_result=qr)
    # 第一次 poll 切换到 2 号环对应颜色 3
    assert tuner.poll(status_107) is None
    assert selected_colors == [3]
    # 第二次 poll 用残弧提示下发底盘微调 (confidence=800)
    now[0] = 100.2
    assert tuner.poll(status_107) is None
    assert len(sent) == 1 and sent[0][0] == 107 and sent[0][3] == 800
    assert tuner._active['history'][-1]['meta']['ring_source'] == 'material_rim_hint_pos_2_color_3'
    # 走完 phase=7 -> phase=4，复拍看到完整圆顶 -> aligned 并发送 confidence=1000
    now[0] = 101.0
    assert tuner.poll(dict(status_107, phase=7)) is None
    now[0] = 101.5
    assert tuner.poll(dict(status_107, phase=4)) is None
    now[0] = 102.0
    phase_step[0] = 1
    res = tuner.poll(status_107)
    assert res is not None and res['status'] == 'aligned'
    assert res['history'][-1]['action'] == 'reset_odom_only'
    assert res['history'][-1]['meta']['ring_source'] == 'material_top_face_pos_2_color_3'
    assert sent[-1] == (107, 0.0, 0.0, 1000)

    # 2. 2 号环对应颜色 (3) 看不到 -> 超时后自动切到 1 号环对应颜色 (2) 用 1 号基准对齐
    sent.clear()
    selected_colors.clear()
    active_color[0] = None
    now[0] = 200.0

    def fetch_only_pos1():
        seq[0] += 1
        if active_color[0] == 2:
            return mat_state(
                now[0], seq[0],
                materials=[{'color_id': 2, 'point_kind': 'top_face_ellipse_center',
                            'center_x': 297.74, 'center_y': 516.95}],
                status='ok',
            )
        return mat_state(now[0], seq[0], status='requested_color_not_seen')

    tuner.fetch_vision = fetch_only_pos1
    tuner.start(status_107, qr_result=qr)
    assert tuner.poll(status_107) is None  # 切到颜色 3 (2 号环)
    assert selected_colors == [3]
    now[0] = 201.2
    assert tuner.poll(status_107) is None  # 超过 1.0s 未看到颜色 3 -> 切到 1 号环
    now[0] = 201.3
    assert tuner.poll(status_107) is None  # 切到颜色 2 (1 号环)
    assert selected_colors == [3, 2]
    now[0] = 201.4
    res2 = tuner.poll(status_107)
    assert res2 is not None and res2['status'] == 'aligned'
    assert res2['history'][-1]['meta']['ring_source'] == 'material_top_face_pos_1_color_2'
    assert res2['history'][-1]['meta']['position_id'] == 1
