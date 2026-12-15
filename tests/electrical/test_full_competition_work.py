"""整车 8 工位完整比赛流程单元测试（101 扫码 -> 102/105 三色抓料 -> 103/106 粗加工放+回抓 -> 104 暂存放置 -> 107 二轮码垛 -> 108 回库）。"""
import json
from pathlib import Path

import pytest

from tools.chassis_button_service import make_full_competition_work
from tools.electrical_route_test import run_closed_loop
from tools.full_competition_work import FullCompetitionWork


def _write_dummy_calibrations(tmp_path):
    origin_model_src = Path('config/arm_ring_origin_model.json')
    origin_model = json.loads(origin_model_src.read_text(encoding='utf-8'))
    cam = origin_model['camera_source']
    res = origin_model['resolution']
    hsv_sha = 'test_hsv_sha256'

    ref_path = tmp_path / 'arm_reference.local.json'
    ref_path.write_text(json.dumps({
        'camera_source': cam,
        'hsv_profile_sha256': hsv_sha,
        'resolution': res,
        'origin_radius_mm': 240.0,
        'reference_pixel': [640.0, 360.0],
    }), encoding='utf-8')

    map_path = tmp_path / 'arm_mapping.local.json'
    map_path.write_text(json.dumps({
        'reference': {
            'camera_source': cam,
            'hsv_profile_sha256': hsv_sha,
            'resolution': res,
            'origin_radius_mm': 240.0,
        },
        'matrix': [[0.2, 0.0], [0.0, 0.2]],
    }), encoding='utf-8')

    floor_path = tmp_path / 'arm_ring_floor.local.json'
    floor_path.write_text(json.dumps({
        'camera_source': cam,
        'resolution': res,
        'camera_flip': 0,
        'camera_undistort': False,
        'photo_z_cdeg': 0,
        'origin_radius_mm': 240.0,
        'max_abs_yaw_deg': 45.0,
        'max_retraction_mm': 80.0,
        'validation_limit_mm': 3.0,
        'fit_points': [
            [200.0, 200.0, -40.0, -40.0],
            [1000.0, 200.0, -40.0, 40.0],
            [1000.0, 600.0, 40.0, 40.0],
            [200.0, 600.0, 40.0, -40.0],
        ],
        'check_points': [
            [600.0, 400.0, 0.0, 0.0],
        ],
    }), encoding='utf-8')

    return {
        'enabled': True,
        'vision_state_url': 'http://127.0.0.1:8090/state',
        'arm_reference_path': str(ref_path),
        'arm_mapping_path': str(map_path),
        'ring_floor_calibration_path': str(floor_path),
        'origin_model_path': str(origin_model_src),
        'align_pick': True,
        'empty_claw_check': True,
        'ring_place_z_cdeg': -127800,
        'stack_place_z_cdeg': -76500,
    }, cam, res, hsv_sha


def test_full_competition_work_preflight_and_switch(tmp_path):
    cfg, cam, res, hsv_sha = _write_dummy_calibrations(tmp_path)

    class FakeClient:
        def __init__(self, tray_enabled=True, tray_count=0):
            self._tray_enabled = tray_enabled
            self._tray_count = tray_count

        def arm_status(self):
            return {
                'state_name': 'READY',
                'origins_valid': True,
                'fault': 0,
                'tray_enabled': self._tray_enabled,
                'tray_uncertain': False,
                'tray_count': self._tray_count,
            }

    def fresh_state():
        return {
            'camera_source': cam,
            'hsv_profile_sha256': hsv_sha,
            'preview': {'source_width': res[0], 'source_height': res[1]},
            'capture': {'valid': True},
        }

    # 开关关闭时不启用
    assert make_full_competition_work(FakeClient(), {'full_competition_work': {'enabled': False}}, lambda **_: None) is None

    # 电控未开启托盘时 preflight 必须明确报错
    work_no_tray = FullCompetitionWork(
        FakeClient(tray_enabled=False), cfg, output_root=tmp_path / 'out', snapshot=fresh_state
    )
    with pytest.raises(RuntimeError, match='ARM_TRAY_ENABLED'):
        work_no_tray.preflight()

    # 托盘非空时 preflight 报错
    work_nonempty = FullCompetitionWork(
        FakeClient(tray_enabled=True, tray_count=2), cfg, output_root=tmp_path / 'out', snapshot=fresh_state
    )
    with pytest.raises(RuntimeError, match='托盘须为空'):
        work_nonempty.preflight()

    # 正常就绪通过 preflight
    work_ok = FullCompetitionWork(
        FakeClient(tray_enabled=True, tray_count=0), cfg, output_root=tmp_path / 'out', snapshot=fresh_state
    )
    assert work_ok.preflight() is True


@pytest.mark.parametrize('field', ['ring_place_z_cdeg', 'ring_reload_z_cdeg', 'stack_place_z_cdeg'])
@pytest.mark.parametrize('invalid', [-136801, 0])
def test_station_z_checked_before_start(tmp_path, field, invalid):
    cfg, *_ = _write_dummy_calibrations(tmp_path)
    cfg[field] = -136800
    FullCompetitionWork(None, cfg, output_root=tmp_path)
    cfg[field] = invalid
    with pytest.raises(ValueError, match=field):
        FullCompetitionWork(None, cfg, output_root=tmp_path)


def test_full_competition_eight_stage_orchestration(tmp_path, monkeypatch):
    """端到端模拟 101->108 全程：验证底盘微调先于云台作业，且各工位任务码组别与动作顺序严格符合比赛逻辑。"""
    cfg, cam, res, hsv_sha = _write_dummy_calibrations(tmp_path)
    cfg.update(ring_place_z_cdeg=-135000, ring_reload_z_cdeg=-133200, stack_place_z_cdeg=-78300)
    calls = []

    def fake_three_color_run_station(self, status, order):
        calls.append(('material', status['work_id'], list(order), self.align_pick, self.empty_claw_check, self.require_standalone_mode))
        return {
            'mode': 'full_competition_work',
            'station': 'material',
            'route_id': status['route_id'],
            'point_index': status['point_index'],
            'work_id': status['work_id'],
            'order': list(order),
            'arm_parked': True,
            'physical_grasp_completed': True,
            'physical_place_completed': False,
            'final_arm': {
                'route_id': status['route_id'],
                'point_index': status['point_index'],
                'work_id': status['work_id'],
                'state_name': 'READY_LEAVE',
                'fault': 0,
                'origins_valid': True,
                'tray_count': 3,
            },
        }

    def fake_ring_run_station(self, status, order):
        assert self.reload_z_cdeg == -133200
        calls.append(('ring', status['work_id'], list(order), self.reload_after_place, self.place_z_cdeg, self.require_standalone_mode))
        return {
            'mode': 'full_competition_work',
            'station': 'processing' if self.reload_after_place else 'storage_round1',
            'route_id': status['route_id'],
            'point_index': status['point_index'],
            'work_id': status['work_id'],
            'order': list(order),
            'arm_parked': True,
            'physical_place_completed': True,
            'physical_grasp_completed': self.reload_after_place,
            'final_arm': {
                'route_id': status['route_id'],
                'point_index': status['point_index'],
                'work_id': status['work_id'],
                'state_name': 'READY_LEAVE',
                'fault': 0,
                'origins_valid': True,
                'tray_count': 3 if self.reload_after_place else 0,
            },
        }

    def fake_stack_run_station(self, status, color_order):
        calls.append(('stack', status['work_id'], list(color_order), self.place_z_cdeg, self.require_standalone_mode))
        return {
            'mode': 'full_competition_work',
            'station': 'storage_stacking',
            'route_id': status['route_id'],
            'point_index': status['point_index'],
            'work_id': status['work_id'],
            'color_order': list(color_order),
            'arm_parked': True,
            'physical_place_completed': True,
            'physical_grasp_completed': False,
            'final_arm': {
                'route_id': status['route_id'],
                'point_index': status['point_index'],
                'work_id': status['work_id'],
                'state_name': 'READY_LEAVE',
                'fault': 0,
                'origins_valid': True,
                'tray_count': 0,
            },
        }

    monkeypatch.setattr('tools.full_competition_work.ThreeColorTrial.run_station', fake_three_color_run_station)
    monkeypatch.setattr('tools.full_competition_work.RingTrial.run_station', fake_ring_run_station)
    monkeypatch.setattr('tools.full_competition_work.StackTrial.run_station', fake_stack_run_station)

    route = {
        'test_mode': 'chassis_route_dry_work',
        'route_id': 20261208,
        'start_zone': 1,
        'work_heading_mode_enabled': False,
        'initial_pose': {'x_mm': 150, 'y_mm': 150, 'yaw_deg': 90},
        'points': [
            {'x_mm': 350, 'y_mm': 1200, 'yaw_deg': 90, 'move_rpm': 80, 'turn_rpm': 15, 'work_id': 101 + i, 'flags': 1}
            for i in range(8)
        ],
        'segments': [
            {'segment': i + 1, 'work_id': 101 + i, 'first_point_index': i, 'last_point_index': i}
            for i in range(8)
        ],
    }

    class FakeRouteClient:
        def __init__(self):
            self.tick = 100
            self.state = 0
            self.phase = 0
            self.point_index = 0

        def status(self):
            self.tick += 50
            wid = route['points'][self.point_index]['work_id'] if self.state == 3 else 0
            return {
                'route_id': route['route_id'] if self.state != 0 else 0,
                'state': self.state,
                'phase': self.phase,
                'point_index': self.point_index,
                'point_count': 8,
                'work_id': wid,
                'fault': 0,
                'chassis_fault': 0,
                'tick': self.tick,
                'x_mm': 350,
                'y_mm': 1200,
                'yaw_deg': 90.0,
            }

        def upload(self, r, test_only=True, start_request_id=None):
            self.state = 1
            return {'state': 1, 'route_id': r['route_id'], 'point_count': len(r['points'])}

        def start(self, rid):
            self.state = 3
            self.phase = 4
            return {'state': 3, 'route_id': rid}

        def work_done(self, rid, pidx, success=True):
            self.point_index = pidx + 1
            if self.point_index >= 8:
                self.state = 4
                self.phase = 0
            else:
                self.state = 3
                self.phase = 4
            return {
                'request': 0x13, 'code': 0, 'route_id': rid,
                'point_index': self.point_index, 'state': self.state,
                'fault': 0, 'chassis_fault': 0,
            }

        def stop(self, rid):
            self.state = 5

    class FakeQRWork:
        def start(self):
            pass

        def poll(self):
            return {'confirmed': True, 'raw': '123+312+321+231'}

        def close(self):
            pass

    class FakeFineTuner:
        def handles(self, work_id):
            return work_id in (103, 104, 106, 107)

        def start(self, status, qr_result=None):
            calls.append(('finetune', status['work_id'], qr_result['raw'] if qr_result else None))

        def poll(self, status):
            return {'status': 'aligned', 'work_id': status['work_id'], 'attempts': 1}

    now = [100.0]

    def fake_clock():
        now[0] += 0.5
        return now[0]

    client = FakeRouteClient()
    full_work = FullCompetitionWork(
        client, cfg, output_root=tmp_path / 'out',
        snapshot=lambda: {
            'camera_source': cam, 'hsv_profile_sha256': hsv_sha,
            'preview': {'source_width': res[0], 'source_height': res[1]},
            'capture': {'valid': True}, 'grasp_any_color_patch_supported': True,
        },
        select_color=lambda c: None,
        clock=fake_clock,
        sleep=lambda _: None,
    )
    res_run = run_closed_loop(
        client, route, station_dwell_s=0.1, poll_s=0.05, timeout_s=120.0,
        log=[], clock=fake_clock, sleep=lambda _: None,
        qr_work=FakeQRWork(), arm_work=full_work, fine_tuner=FakeFineTuner(),
    )
    assert res_run['result'] == 'done', res_run.get('error')
    assert res_run['test_stations_completed'] == 8
    assert calls == [
        ('material', 102, [1, 2, 3], True, True, False),
        ('finetune', 103, '123+312+321+231'),
        ('ring', 103, [3, 1, 2], True, -135000, False),
        ('finetune', 104, '123+312+321+231'),
        ('ring', 104, [3, 1, 2], False, -135000, False),
        ('material', 105, [3, 2, 1], True, True, False),
        ('finetune', 106, '123+312+321+231'),
        ('ring', 106, [2, 3, 1], True, -135000, False),
        ('finetune', 107, '123+312+321+231'),
        ('stack', 107, [3, 2, 1], -78300, False),
    ]
