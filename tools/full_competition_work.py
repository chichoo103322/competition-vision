"""整车比赛全流程工位作业编排器（102/105 原料区抓取、103/106 粗加工放+回抓、104 暂存放置、107 二轮同色码垛）。

完全复用已通过独立验证的 ThreeColorTrial、RingTrial、StackTrial 与本地 material-vision HTTP 服务，
零相机抢占冲突，并在 chassis_button.local.json 中通过 full_competition_work.enabled 开关随时切换。
"""
import json
from pathlib import Path
import time
from types import SimpleNamespace
from urllib.parse import urlsplit, urlunsplit
from urllib.request import Request, urlopen

import cv2
import numpy as np

from pi_vision.config import load_config
from pi_vision.hsv_profile import load_profile, validate_profile
from pi_vision.task_confirmation import parse_competition_task
from tools.arm_ring_predict import load_origin_model
from tools.arm_ring_trial import (
    DEFAULT_PLACE_Z_CDEG,
    RingObserver,
    RingTrial,
    load_floor_calibration,
    validate_tray_z_cdeg,
)
from tools.arm_stack_trial import (
    DEFAULT_STACK_Z_CDEG,
    StackBaseDetector,
    StackObserver,
    StackTrial,
)
from tools.arm_three_color_trial import (
    DEFAULT_ALIGN_PICK_DROP_CDEG,
    ThreeColorTrial,
    TrialTuning,
)


def _derive_url(state_url, path):
    parts = urlsplit(state_url)
    return urlunsplit((parts.scheme, parts.netloc, path, '', ''))


class _HttpFrameSource:
    """从 material-vision.service 的 /frame.jpg 拉取实时画面供 StackObserver 使用，避免抢占相机设备。"""

    def __init__(self, frame_url, *, fetch_jpeg=None, target_size=None, clock=time.monotonic):
        self.frame_url = frame_url
        self._fetch_jpeg = fetch_jpeg
        self.target_size = None if target_size is None else (int(target_size[0]), int(target_size[1]))
        self.clock = clock
        self._seq = 0

    def latest(self):
        if self._fetch_jpeg is not None:
            result = self._fetch_jpeg()
            if result is None:
                return None
            seq, acquired, img = result
        else:
            with urlopen(self.frame_url, timeout=2.0) as reply:
                frame_id = int(reply.headers.get('X-Frame-Id', '0'))
                age_ms = float(reply.headers.get('X-Capture-Age-Ms', '0'))
                data = reply.read()
            img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
            if img is None or img.size == 0:
                return None
            seq = frame_id if frame_id > 0 else self._seq + 1
            self._seq = seq
            acquired = self.clock() - max(0.0, age_ms) / 1000.0
        if self.target_size is not None and (img.shape[1], img.shape[0]) != self.target_size:
            img = cv2.resize(img, self.target_size, interpolation=cv2.INTER_LINEAR)
        return seq, acquired, img


class FullCompetitionWork:
    """整车 102~107 工位统一作业适配器，接入 electrical_route_test.run_closed_loop 的 arm_work 接口。"""

    mode = 'full_competition_work'

    def __init__(self, client, config, *, output_root, emit=lambda **_: None,
                 clock=time.monotonic, sleep=time.sleep,
                 snapshot=None, select_color=None, patch_snapshot=None,
                 stack_frame_source=None):
        if not isinstance(config, dict) or config.get('enabled') is not True:
            raise ValueError('full_competition_work must be explicitly enabled')
        self.client = client
        self.config = dict(config)
        self.output_root = Path(output_root)
        self.emit = emit
        self.clock = clock
        self.sleep = sleep
        self.results = []
        self._pending = None

        self.vision_state_url = self.config.get('vision_state_url', 'http://127.0.0.1:8090/state')
        self.material_target_url = _derive_url(self.vision_state_url, '/material-target')
        self.frame_jpg_url = _derive_url(self.vision_state_url, '/frame.jpg')

        self.snapshot = snapshot or self._default_snapshot
        self.select_color = select_color or self._default_select_color
        self._custom_patch_snapshot = patch_snapshot
        self._custom_stack_frame_source = stack_frame_source

        self.arm_reference = json.loads(Path(self.config['arm_reference_path']).read_text(encoding='utf-8'))
        self.arm_mapping = json.loads(Path(self.config['arm_mapping_path']).read_text(encoding='utf-8'))
        cam_cfg_path = self.config.get('camera_config_path')
        if cam_cfg_path:
            self.camera_config = load_config(Path(cam_cfg_path)).camera
        else:
            res = self.arm_reference['resolution']
            self.camera_config = SimpleNamespace(
                source=self.arm_reference['camera_source'],
                width=int(res[0]),
                height=int(res[1]),
                flip=0,
                undistort=False,
            )
        self.floor_calibration = load_floor_calibration(
            Path(self.config['ring_floor_calibration_path']),
            self.camera_config,
            lower=False,
        )
        self.origin_model = load_origin_model(
            Path(self.config['origin_model_path']),
            camera=self.camera_config,
        )
        hsv_path = self.config.get('hsv_profile_path')
        self.hsv_profile = load_profile(Path(hsv_path)) if hsv_path else validate_profile(None)

        # 原料区 102/105 参数：默认三轴联动 ALIGN_PICK + 6cm 防空爪复核
        self.align_pick = bool(self.config.get('align_pick', True))
        self.direct_pick_after_align = bool(self.config.get('direct_pick_after_align', True))
        self.empty_claw_check = bool(self.config.get('empty_claw_check', True))
        self.mid_drop_check_mm = float(self.config.get('mid_drop_check_mm', 60.0))
        self.grasp_check_radius_px = float(self.config.get('grasp_check_radius_px', 340.0))
        self.grasp_check_min_area_px = int(self.config.get('grasp_check_min_area_px', 1200))
        self.max_empty_claw_retries = int(self.config.get('max_empty_claw_retries', 3))
        self.align_pick_drop_cdeg = int(self.config.get('align_pick_drop_cdeg', DEFAULT_ALIGN_PICK_DROP_CDEG))
        self.material_tuning = TrialTuning(
            tolerance_px=float(self.config.get('material_tolerance_px', 60.0)),
            confirm_frames=int(self.config.get('material_confirm_frames', 2)),
            confirm_span_s=float(self.config.get('material_confirm_span_s', 0.0)),
            settle_s=float(self.config.get('material_settle_s', 0.0)),
            wide_tray_yaw=bool(self.config.get('wide_tray_yaw', False)),
            follow_controller_limits=True,
        )

        # 粗加工 103/106 & 首轮暂存 104 参数
        self.ring_place_z_cdeg = int(self.config.get('ring_place_z_cdeg', DEFAULT_PLACE_Z_CDEG))
        self.ring_reload_z_cdeg = int(self.config.get('ring_reload_z_cdeg', self.ring_place_z_cdeg))
        self.ring_place_z_by_work = {
            int(k): int(v) for k, v in (self.config.get('ring_place_z_by_work') or {}).items()
        }
        self.ring_reload_z_by_work = {
            int(k): int(v) for k, v in (self.config.get('ring_reload_z_by_work') or {}).items()
        }
        self.ring_radial_offset_mm = float(self.config.get('ring_radial_offset_mm', 0.0))
        self.ring_tangent_offset_mm = float(self.config.get('ring_tangent_offset_mm', 0.0))
        self.ring_yaw_offset_deg = float(self.config.get('ring_yaw_offset_deg', 0.0))
        self.ring_batch_observe_all = bool(self.config.get('ring_batch_observe_all', False))
        self.ring_max_jitter_px = float(self.config.get('ring_max_jitter_px', 3.0))
        self.ring_layout_fallback_after_s = float(self.config.get('ring_layout_fallback_after_s', 0.6))

        # 第二轮暂存同色码垛 107 参数
        self.stack_place_z_cdeg = int(self.config.get('stack_place_z_cdeg', DEFAULT_STACK_Z_CDEG))
        # 在发车前校验全部工位，避免取完三件物料才发现放料或回抓高度无效。
        validate_tray_z_cdeg('ring_place_z_cdeg', self.ring_place_z_cdeg)
        validate_tray_z_cdeg('ring_reload_z_cdeg', self.ring_reload_z_cdeg)
        for wid, z_val in self.ring_place_z_by_work.items():
            validate_tray_z_cdeg(f'ring_place_z_by_work[{wid}]', z_val)
        for wid, z_val in self.ring_reload_z_by_work.items():
            validate_tray_z_cdeg(f'ring_reload_z_by_work[{wid}]', z_val)
        validate_tray_z_cdeg('stack_place_z_cdeg', self.stack_place_z_cdeg)
        self.stack_radial_offset_mm = float(self.config.get('stack_radial_offset_mm', 0.0))
        self.stack_tangent_offset_mm = float(self.config.get('stack_tangent_offset_mm', 0.0))
        self.stack_yaw_offset_deg = float(self.config.get('stack_yaw_offset_deg', 0.0))
        self.stack_batch_observe_all = bool(self.config.get('stack_batch_observe_all', False))
        self.stack_allow_centroid_after_s = float(self.config.get('stack_allow_centroid_after_s', 3.0))

    def _default_snapshot(self):
        with urlopen(self.vision_state_url, timeout=3.0) as reply:
            return json.load(reply)

    def _default_select_color(self, color_id):
        req = Request(
            self.material_target_url,
            data=json.dumps({'color_id': int(color_id)}).encode(),
            headers={'Content-Type': 'application/json'},
            method='POST',
        )
        with urlopen(req, timeout=3.0):
            pass

    def _make_patch_snapshot(self, state):
        if not self.empty_claw_check:
            return None
        if self._custom_patch_snapshot is not None:
            return self._custom_patch_snapshot
        if state.get('grasp_color_patch_supported'):
            def patch_snapshot(x, y, radius, timeout):
                url = _derive_url(self.vision_state_url, f'/grasp-patch/{x}/{y}/{radius}')
                with urlopen(url, timeout=timeout) as reply:
                    return json.load(reply)
            return patch_snapshot

        ref_w, ref_h = self.arm_reference['resolution']

        def frame_any_color_snapshot(x, y, radius, timeout):
            with urlopen(self.frame_jpg_url, timeout=timeout) as reply:
                frame_id = int(reply.headers.get('X-Frame-Id', '0'))
                age_ms = float(reply.headers.get('X-Capture-Age-Ms', '0'))
                data = reply.read()
            img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
            if img is None or img.size == 0:
                return None
            h, w = img.shape[:2]
            sx, sy = w / ref_w, h / ref_h
            cx = max(0, min(w - 1, round(x * sx)))
            cy = max(0, min(h - 1, round(y * sy)))
            r = max(1, min(max(h, w), round(radius * min(sx, sy))))
            left, top = max(0, cx - r), max(0, cy - r)
            crop = img[top:cy + r + 1, left:cx + r + 1]
            hsv = cv2.cvtColor(cv2.GaussianBlur(crop, (5, 5), 0), cv2.COLOR_BGR2HSV)
            mask = cv2.inRange(hsv, (0, 50, 35), (179, 255, 255))
            circle = np.zeros_like(mask)
            cv2.circle(circle, (cx - left, cy - top), r, 255, -1)
            mask &= circle
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
            _, _, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
            area_px = round(int(stats[1:, cv2.CC_STAT_AREA].max(initial=0)) / (sx * sy))
            return dict(
                source='frame_jpg',
                frame_id=frame_id,
                acquired=self.clock() - max(0.0, age_ms) / 1000.0,
                any_color=True,
                area_px=area_px,
            )

        return frame_any_color_snapshot

    def preflight(self):
        arm = self.client.arm_status()
        if (arm.get('state_name') not in ('READY', 'READY_LEAVE')
                or not arm.get('origins_valid') or arm.get('fault')):
            raise RuntimeError(
                f'整车云台未就绪：state={arm.get("state_name")}, '
                f'origins_valid={arm.get("origins_valid")}, fault={arm.get("fault")}'
            )
        if not arm.get('tray_enabled'):
            raise RuntimeError('电控固件未启用托盘功能 (ARM_TRAY_ENABLED=0)，无法执行整车抓取/放置')
        if arm.get('tray_uncertain'):
            raise RuntimeError('电控报告托盘状态不确定，请检查清理后再发车')
        if arm.get('tray_count') != 0:
            raise RuntimeError(f'发车前托盘须为空，当前 tray_count={arm.get("tray_count")}')
        state = self.snapshot()
        capture = state.get('capture') or {}
        if (state.get('camera_source') != self.arm_reference['camera_source']
                or state.get('hsv_profile_sha256') != self.arm_reference['hsv_profile_sha256']
                or [state.get('preview', {}).get('source_width'),
                    state.get('preview', {}).get('source_height')] != self.arm_reference['resolution']
                or capture.get('valid') is not True):
            raise RuntimeError('物料/圆环视觉服务状态与标定文件不匹配或无新鲜帧')
        return True

    def start(self, status, qr_result):
        work_id = int(status['work_id'])
        if work_id not in (102, 103, 104, 105, 106, 107):
            raise ValueError(f'不支持的整车云台作业工位 work_id={work_id}')
        if (not isinstance(qr_result, dict) or qr_result.get('confirmed') is not True
                or qr_result.get('route_id') != status['route_id']):
            raise RuntimeError(f'工位 {work_id} 缺少当前路线的已确认二维码任务码')
        code = parse_competition_task(qr_result['raw'])
        self._pending = (dict(status), code)
        self.emit(event='FULL_COMPETITION_STATION_START', route_id=status['route_id'],
                  point_index=status['point_index'], work_id=work_id, task_code=qr_result['raw'])

    def poll(self, status):
        if self._pending is None:
            return None
        saved_status, code = self._pending
        self._pending = None
        work_id = int(saved_status['work_id'])
        station_dir = self.output_root / f'route_{saved_status["route_id"]}_work_{work_id}_pt_{saved_status["point_index"]}'
        station_dir.mkdir(parents=True, exist_ok=True)

        if work_id in (102, 105):
            order = [int(c) for c in (code.group1 if work_id == 102 else code.group3)]
            state_caps = self.snapshot()
            trial = ThreeColorTrial(
                self.client,
                self.arm_reference,
                self.arm_mapping,
                self.snapshot,
                self.select_color,
                station_dir,
                real_tray=True,
                tuning=self.material_tuning,
                empty_claw_check=self.empty_claw_check,
                patch_snapshot=self._make_patch_snapshot(state_caps),
                max_empty_claw_retries=self.max_empty_claw_retries,
                mid_drop_check_mm=self.mid_drop_check_mm,
                grasp_check_radius_px=self.grasp_check_radius_px,
                grasp_check_min_area_px=self.grasp_check_min_area_px,
                direct_pick_after_align=self.direct_pick_after_align,
                align_pick=self.align_pick,
                align_pick_drop_cdeg=self.align_pick_drop_cdeg,
                clock=self.clock,
                sleep=self.sleep,
                require_standalone_mode=False,
            )
            result = trial.run_station(saved_status, order)
        elif work_id in (103, 104, 106):
            order = [int(p) for p in (code.group2 if work_id in (103, 104) else code.group4)]
            reload_after = work_id in (103, 106)
            observer = RingObserver(
                self.snapshot,
                [self.camera_config.width, self.camera_config.height],
                confirm_frames=3,
                confirm_span_s=0.08,
                poll_sleep=0.02,
                max_jitter_px=self.ring_max_jitter_px,
                clock=self.clock,
                sleep=self.sleep,
            )
            trial = RingTrial(
                self.client,
                station_dir,
                self.floor_calibration,
                observer,
                lower=False,
                real_tray=True,
                place_z_cdeg=self.ring_place_z_by_work.get(work_id, self.ring_place_z_cdeg),
                reload_z_cdeg=self.ring_reload_z_by_work.get(work_id, self.ring_reload_z_cdeg),
                reload_after_place=reload_after,
                radial_offset_mm=self.ring_radial_offset_mm,
                tangent_offset_mm=self.ring_tangent_offset_mm,
                yaw_offset_deg=self.ring_yaw_offset_deg,
                batch_observe_all=self.ring_batch_observe_all,
                layout_fallback_after_s=self.ring_layout_fallback_after_s,
                origin_model=self.origin_model,
                clock=self.clock,
                sleep=self.sleep,
                require_standalone_mode=False,
            )
            result = trial.run_station(saved_status, order)
        elif work_id == 107:
            color_order = [int(c) for c in code.group3]
            frame_source = self._custom_stack_frame_source or _HttpFrameSource(
                self.frame_jpg_url,
                target_size=(self.camera_config.width, self.camera_config.height),
                clock=self.clock,
            )
            detector = StackBaseDetector(profile=self.hsv_profile)
            observer = StackObserver(
                frame_source,
                detector,
                confirm_frames=3,
                confirm_span_s=0.08,
                poll_sleep=0.02,
                clock=self.clock,
                sleep=self.sleep,
            )
            trial = StackTrial(
                self.client,
                station_dir,
                self.floor_calibration,
                observer,
                self.origin_model,
                work_id=107,
                assume_origin=False,
                place_z_cdeg=self.stack_place_z_cdeg,
                radial_offset_mm=self.stack_radial_offset_mm,
                tangent_offset_mm=self.stack_tangent_offset_mm,
                yaw_offset_deg=self.stack_yaw_offset_deg,
                batch_observe_all=self.stack_batch_observe_all,
                allow_centroid_after_s=self.stack_allow_centroid_after_s,
                clock=self.clock,
                sleep=self.sleep,
                require_standalone_mode=False,
            )
            result = trial.run_station(saved_status, color_order)
        else:
            raise ValueError(f'未知工位 work_id={work_id}')

        self.results.append(result)
        self.emit(event='FULL_COMPETITION_STATION_DONE', route_id=saved_status['route_id'],
                  point_index=saved_status['point_index'], work_id=work_id,
                  station=result.get('station'), arm_parked=result.get('arm_parked'))
        return result

    def close(self):
        self._pending = None
