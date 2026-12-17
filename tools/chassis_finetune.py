"""底盘到站微调模块（纯底盘微调，绝不触发任何云台抓取/放置动作）。

支持两类工位微调，统一通过电控 TYPE_VISION (0x30) 接口下发车体坐标系微调量：
1. 粗加工区 (103/106) 与首轮暂存区 (104)：利用既有 OriginPlacementModel 计算相对停车基准的地面位移。
   优先读 2 号环；启用工位基准后，2 号缺失时可用唯一识别的 1 号或 3 号估计位移。
2. 启停区 (108)：读取激光雷达 /state 的近场点云，与预先录制的理想启停区点云模板做 2D 截断 ICP 匹配，
   计算回库偏差并微调底盘入框。

同时向下兼容尚未烧录 phase=7 微调固件的旧版电控：发送 TYPE_VISION 后若未切入 phase=7，
会记录日志并平滑放行，不阻塞底盘全程测试。
"""
import argparse
import json
import math
from pathlib import Path
import time
from urllib.parse import urlsplit, urlunsplit
from urllib.request import Request, urlopen

import numpy as np

from pi_vision.task_confirmation import parse_competition_task
from tools.arm_ring_predict import (
    ORIGIN_HORIZONTAL_TOLERANCE_CDEG,
    ORIGIN_Z_TOLERANCE_CDEG,
    load_origin_model,
)

VISUAL_STATIONS = {103: 'rough', 104: 'storage', 106: 'rough'}
VISUAL_FINE_TUNE_WORKS = frozenset(VISUAL_STATIONS)
STACK_VISUAL_STATIONS = {107: 'storage'}
STACK_FINE_TUNE_WORKS = frozenset(STACK_VISUAL_STATIONS)
TURNTABLE_COARSE_WORKS = frozenset({102, 105})
HOME_FINE_TUNE_WORKS = frozenset({108})
FINE_TUNE_PHASE = 7
RING_LAYOUT_TOLERANCE_PX = 25.0


def _http_get_json(url, timeout=1.5):
    with urlopen(url, timeout=timeout) as resp:
        return json.loads(resp.read().decode('utf-8'))


def _http_post_json(url, payload, timeout=1.5):
    body = json.dumps(payload).encode('utf-8')
    req = Request(url, data=body, method='POST', headers={'Content-Type': 'application/json'})
    with urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode('utf-8'))


def _derive_material_target_url(vision_state_url):
    parts = urlsplit(vision_state_url)
    return urlunsplit((parts.scheme, parts.netloc, '/material-target', '', ''))


def _derive_frame_jpg_url(vision_state_url):
    parts = urlsplit(vision_state_url)
    return urlunsplit((parts.scheme, parts.netloc, '/frame.jpg', '', ''))


def _http_get_bgr(url, timeout=1.5):
    import cv2
    with urlopen(url, timeout=timeout) as resp:
        data = resp.read()
    img = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
    return None if img is None or img.size == 0 else img


def stack_target_colors_from_task(qr_result, *, route_id=None):
    """按前两组任务码 (group1 颜色 + group2 位置) 返回第二轮暂存区 107 的对齐顺序 [(2, c2), (1, c1), (3, c3)]。"""
    if not isinstance(qr_result, dict) or qr_result.get('confirmed') is not True:
        return None
    if route_id is not None and qr_result.get('route_id') is not None and qr_result.get('route_id') != route_id:
        return None
    raw = qr_result.get('raw') or qr_result.get('text')
    if not isinstance(raw, str) or not raw.strip():
        return None
    try:
        code = parse_competition_task(raw)
    except ValueError:
        return None
    pos_to_color = {int(pos): int(color) for color, pos in zip(code.group1, code.group2)}
    return [(pos, pos_to_color[pos]) for pos in (2, 1, 3)]


def _wrap_deg(angle_deg):
    while angle_deg >= 180.0:
        angle_deg -= 360.0
    while angle_deg < -180.0:
        angle_deg += 360.0
    return angle_deg


def _ring_points(vision_state, acquired_not_before_s):
    state = vision_state or {}
    observation = state.get('ring_observation') or {}
    if observation.get('valid') is not True:
        return None, None, 'ring_observation_' + str(observation.get('status', 'missing'))
    captured_s = observation.get('acquired_monotonic_s')
    if (type(captured_s) not in (int, float) or not math.isfinite(captured_s)
            or captured_s < acquired_not_before_s or not observation.get('source_sequence')):
        return None, None, 'ring_frame_not_fresh'
    rings = state.get('rings') or []
    if not rings:
        return None, None, 'no_rings'

    valid_pts = []
    numbered = {1: [], 2: [], 3: []}
    for ring in rings:
        cx, cy = ring.get('center_x'), ring.get('center_y')
        if type(cx) not in (int, float) or type(cy) not in (int, float) or not (math.isfinite(cx) and math.isfinite(cy)):
            continue
        pt = (float(cx), float(cy))
        valid_pts.append(pt)
        pid = ring.get('position_id')
        if ring.get('position_status') == 'candidate' and type(pid) is int and pid in numbered:
            numbered[pid].append(pt)
    return valid_pts, numbered, None


def extract_center_ring_px(vision_state, *, acquired_not_before_s, frame_center_x=640.0,
                           require_position_id=False):
    """提取新帧中的 2 号环。几何推断只供非控制诊断使用。"""
    valid_pts, numbered, reason = _ring_points(vision_state, acquired_not_before_s)
    if reason:
        return None, reason
    pos1_pts, pos2_candidates, pos3_pts = (numbered[i] for i in (1, 2, 3))

    if len(pos2_candidates) == 1:
        return pos2_candidates[0], 'position_2'
    if len(pos2_candidates) > 1:
        return None, 'position_2_ambiguous'
    if require_position_id:
        return None, 'position_2_missing'
    if len(pos1_pts) == 1 and len(pos3_pts) == 1:
        return (0.5 * (pos1_pts[0][0] + pos3_pts[0][0]), 0.5 * (pos1_pts[0][1] + pos3_pts[0][1])), 'midpoint_1_3'

    # 几何兜底：全画幅 1280x720 大框视野下，不依赖高处易受反光影响的数字识别，按 1-2-3 共线间距锁定 2 号环
    valid_pts.sort(key=lambda p: p[0])
    if len(valid_pts) == 3:
        d1 = math.hypot(valid_pts[1][0] - valid_pts[0][0], valid_pts[1][1] - valid_pts[0][1])
        d2 = math.hypot(valid_pts[2][0] - valid_pts[1][0], valid_pts[2][1] - valid_pts[1][1])
        dy_span = max(p[1] for p in valid_pts) - min(p[1] for p in valid_pts)
        if 240.0 <= d1 <= 520.0 and 240.0 <= d2 <= 520.0 and dy_span <= 140.0:
            return valid_pts[1], 'middle_of_three'
    if len(valid_pts) == 2:
        sep = math.hypot(valid_pts[1][0] - valid_pts[0][0], valid_pts[1][1] - valid_pts[0][1])
        dy = abs(valid_pts[1][1] - valid_pts[0][1])
        if 240.0 <= sep <= 520.0 and dy <= 120.0:
            nearest = min(valid_pts, key=lambda p: abs(p[0] - frame_center_x))
            if abs(nearest[0] - frame_center_x) <= 360.0:
                return nearest, 'nearest_center_of_two'

    return None, 'position_2_missing'


def _select_unnumbered_reference_sample(valid_pts, reference):
    """匹配三环基准的左右顺序与相对位置。单环和双环无法区分相邻编号。"""
    if len(valid_pts) != 3:
        return None, 'no_unique_numbered_ring'
    ordered = sorted(reference['rings_px'].items(), key=lambda item: item[1][0])
    observed = sorted(valid_pts, key=lambda point: point[0])
    index = next(i for i, (number, _) in enumerate(ordered) if number == '2')
    expected = np.asarray([point for _, point in ordered])
    if np.any(np.diff(expected[:, 0]) <= 2 * RING_LAYOUT_TOLERANCE_PX):
        return None, 'ring_layout_mismatch'
    offsets = np.asarray(observed) - expected
    # Only compare translations from the same settled photo pose. This
    # tolerance is the agreement of the three centers, not a motion limit.
    spread = np.linalg.norm(offsets - offsets[index], axis=1)
    if np.any(spread > RING_LAYOUT_TOLERANCE_PX):
        return None, 'ring_layout_mismatch'
    return (observed[index], ordered[index][1]), 'partial_three_ring_geometry'


def _reference_sample(state, reference, acquired_not_before_s, *, allow_partial_rings=True,
                      preferred_number=None):
    """返回同编号环的原图观测及停车基准；无编号残弧时可按拟合圆心兜底。"""
    valid_pts, numbered, reason = _ring_points(state, acquired_not_before_s)
    if reason:
        return None, reason
    preview = state.get('preview') or {}
    size = [preview.get('source_width'), preview.get('source_height')]
    if size != reference['resolution'] or state.get('camera_source') != reference['camera_source']:
        return None, 'visual_reference_camera_mismatch'
    if len(numbered[2]) > 1:
        return None, 'position_2_ambiguous'
    order = ((preferred_number, *(n for n in (2, 1, 3) if n != preferred_number))
             if preferred_number in (1, 2, 3) else (2, 1, 3))
    for number in order:
        if len(numbered[number]) == 1:
            return (numbered[number][0], reference['rings_px'][str(number)]), f'position_{number}'
    if any(len(pts) > 1 for pts in numbered.values()):
        return None, 'no_unique_numbered_ring'
    fitted_centers = {'independent_concentric_circle_fit', 'partial_concentric_arc_fit'}
    if allow_partial_rings and all(r.get('center_method') in fitted_centers for r in state['rings']):
        return _select_unnumbered_reference_sample(valid_pts, reference)
    return None, 'no_unique_numbered_ring'


def _load_visual_references(path):
    data = json.loads(Path(path).read_text(encoding='utf-8'))
    if data.get('schema_version') != 1:
        raise ValueError('unsupported chassis visual reference schema')
    references = data['stations']
    for station, entry in references.items():
        width, height = entry['resolution']
        if min(width, height) <= 0 or not entry['camera_source']:
            raise ValueError(f'invalid camera for chassis visual reference {station}')
        for number in ('1', '2', '3'):
            x, y = entry['rings_px'][number]
            if not (0 <= x < width and 0 <= y < height):
                raise ValueError(f'invalid ring {number} for chassis visual reference {station}')
    return references


def extract_lidar_xy_m(lidar_state, *, min_range_m=0.22, max_range_m=2.2, angle_sign=None):
    """从雷达 /state 提取近场二维笛卡尔点云（单位：米，雷达/车体局部坐标系）。"""
    if not lidar_state or lidar_state.get('valid') is not True:
        return None
    frame = lidar_state.get('frame') or {}
    raw_pts = frame.get('points') or []
    if not raw_pts:
        return None
    if angle_sign is None:
        nav_sign = ((lidar_state.get('navigation') or {}).get('settings') or {}).get('angle_sign', -1)
        angle_sign = -1 if int(nav_sign) < 0 else 1
    pts = []
    for item in raw_pts:
        if len(item) < 2:
            continue
        ang, r = float(item[0]) * angle_sign, float(item[1])
        if math.isfinite(ang) and math.isfinite(r) and min_range_m <= r <= max_range_m:
            pts.append((math.cos(ang) * r, math.sin(ang) * r))
    if len(pts) < 20:
        return None
    return np.asarray(pts, dtype=float)


def align_lidar_2d_icp(current_xy_m, template_xy_m, *, max_iters=45,
                       inlier_dist_m=0.18, min_inliers=20):
    """2D 截断 ICP：求从当前点云到模板点云的刚体变换，返回底盘需补偿的 (dx_mm, dy_mm, dyaw_deg, stats)。

    几何含义：若车身相对理想模板偏了 (ex, ey, eyaw)，则当前扫到的静止环境点 P_cur 与模板点 P_tpl 满足
    P_tpl ≈ R(eyaw) * P_cur + [ex, ey]。因此为了让当前点云与模板重合，底盘需要反向补偿 (-ex, -ey, -eyaw)。
    """
    if current_xy_m is None or template_xy_m is None:
        return None
    src = np.asarray(current_xy_m, dtype=float)
    tpl = np.asarray(template_xy_m, dtype=float)
    if len(src) < min_inliers or len(tpl) < min_inliers:
        return None
    # 均匀降采样以保证树莓派单次匹配 < 20 ms
    if len(src) > 180:
        idx = np.linspace(0, len(src) - 1, 180, dtype=int)
        src = src[idx]
    if len(tpl) > 220:
        idx = np.linspace(0, len(tpl) - 1, 220, dtype=int)
        tpl = tpl[idx]

    rot = np.eye(2, dtype=float)
    trans = np.zeros(2, dtype=float)
    inlier_count = 0
    rmse_m = float('inf')

    for step in range(max_iters):
        thresh = inlier_dist_m if step < 15 else min(inlier_dist_m, 0.06)
        transformed = (src @ rot.T) + trans
        diff = transformed[:, None, :] - tpl[None, :, :]
        dist2 = np.sum(diff * diff, axis=2)
        nn_idx = np.argmin(dist2, axis=1)
        nn_dist = np.sqrt(dist2[np.arange(len(src)), nn_idx])
        mask = nn_dist <= thresh
        inlier_count = int(np.sum(mask))
        if inlier_count < min_inliers:
            return None
        p = transformed[mask]
        q = tpl[nn_idx[mask]]
        rmse_m = float(np.sqrt(np.mean(nn_dist[mask] ** 2)))
        pm = p.mean(axis=0)
        qm = q.mean(axis=0)
        pc = p - pm
        qc = q - qm
        h_mat = pc.T @ qc
        u_mat, _, vt_mat = np.linalg.svd(h_mat)
        d_rot = vt_mat.T @ u_mat.T
        if np.linalg.det(d_rot) < 0:
            vt_mat[-1, :] *= -1.0
            d_rot = vt_mat.T @ u_mat.T
        d_trans = qm - (pm @ d_rot.T)
        rot = d_rot @ rot
        trans = (trans @ d_rot.T) + d_trans
        if step >= 15 and float(np.linalg.norm(d_trans)) < 2e-4 and abs(math.atan2(d_rot[1, 0], d_rot[0, 0])) < 2e-4:
            break

    # P_tpl ≈ R * P_cur + t => 车身相对模板的当前位姿误差为 (ex, ey, eyaw) = (t_x, t_y, atan2(R10, R00))
    # 车体坐标系下需要补偿的微调量为 (-t_x, -t_y, -eyaw)
    eyaw_rad = math.atan2(rot[1, 0], rot[0, 0])
    # 将平移误差旋回当前车体坐标系
    c, s = math.cos(-eyaw_rad), math.sin(-eyaw_rad)
    dx_body_m = -(c * trans[0] - s * trans[1])
    dy_body_m = -(s * trans[0] + c * trans[1])
    dyaw_deg = _wrap_deg(-math.degrees(eyaw_rad))
    inlier_ratio = inlier_count / float(len(src))
    return (
        dx_body_m * 1000.0,
        dy_body_m * 1000.0,
        dyaw_deg,
        dict(inliers=inlier_count, inlier_ratio=round(inlier_ratio, 3), rmse_mm=round(rmse_m * 1000.0, 2)),
    )


class ChassisFineTuner:
    """底盘到站微调控制器（用于 electrical_route_test.run_closed_loop，零机械臂抓放动作）。"""

    def __init__(self, client, settings, *, start_zone=1,
                 fetch_vision=None, fetch_lidar=None, select_material_color=None,
                 fetch_frame_bgr=None, turntable_detector=None,
                 origin_model=None, home_templates=None,
                 emit=lambda **_: None, clock=time.monotonic):
        self.client = client
        self.settings = dict(settings or {})
        self.start_zone = int(start_zone)
        self.emit = emit
        self.clock = clock

        self.vision_url = self.settings.get('vision_state_url', 'http://127.0.0.1:8090/state')
        self.lidar_url = self.settings.get('lidar_state_url', 'http://127.0.0.1:8766/state')
        self.material_target_url = self.settings.get('material_target_url') or _derive_material_target_url(self.vision_url)
        self.frame_jpg_url = self.settings.get('frame_jpg_url') or _derive_frame_jpg_url(self.vision_url)
        self.fetch_vision = fetch_vision or (lambda: _http_get_json(self.vision_url))
        self.fetch_lidar = fetch_lidar or (lambda: _http_get_json(self.lidar_url))
        self.fetch_frame_bgr = fetch_frame_bgr or (lambda: _http_get_bgr(self.frame_jpg_url))
        self.select_material_color = select_material_color or (
            lambda color_id: _http_post_json(self.material_target_url, {'color_id': int(color_id)})
        )

        self.visual_works = set(self.settings.get('visual_works', sorted(VISUAL_FINE_TUNE_WORKS)))
        self.stack_visual_works = set(self.settings.get('stack_visual_works', sorted(STACK_FINE_TUNE_WORKS)))
        self.turntable_coarse_enabled = bool(self.settings.get('turntable_coarse_enabled', False))
        self.turntable_coarse_works = set(self.settings.get('turntable_coarse_works', sorted(TURNTABLE_COARSE_WORKS)))
        self.turntable_coarse_tolerance_mm = float(self.settings.get('turntable_coarse_tolerance_mm', 45.0))
        self.turntable_x_deadband_mm = float(self.settings.get('turntable_x_deadband_mm', 25.0))
        self.turntable_y_tolerance_mm = float(self.settings.get('turntable_y_tolerance_mm', 30.0))
        self.turntable_max_step_mm = float(self.settings.get('turntable_max_step_mm', 65.0))
        self.turntable_blind_step_mm = float(self.settings.get('turntable_blind_step_mm', -50.0))
        self.turntable_max_blind_steps = int(self.settings.get('turntable_max_blind_steps', 2))
        self.turntable_observe_timeout_s = float(self.settings.get('turntable_observe_timeout_s', 0.5))
        self.turntable_wait_still_timeout_s = float(self.settings.get('turntable_wait_still_timeout_s', 3.0))
        self.turntable_confirm_frames = max(1, int(self.settings.get('turntable_confirm_frames', 3)))
        self.turntable_confirm_span_s = float(self.settings.get('turntable_confirm_span_s', 0.14))
        self.turntable_max_still_jitter_px = float(self.settings.get('turntable_max_still_jitter_px', 14.0))
        self.turntable_bottom_band_px = float(self.settings.get('turntable_bottom_band_px', 80.0))
        tt_ref_px = self.settings.get('turntable_reference_px')
        self.turntable_reference_px = tuple(float(v) for v in (tt_ref_px or (648.0, 505.0)))
        tt_res = self.settings.get('turntable_source_resolution')
        self.turntable_source_resolution = tuple(int(v) for v in (tt_res or (1280, 720)))
        tt_mat = self.settings.get('turntable_mapping_matrix')
        tt_map_path = self.settings.get('turntable_mapping_path')
        if tt_mat is None and tt_map_path and Path(tt_map_path).exists():
            tt_mat = json.loads(Path(tt_map_path).read_text(encoding='utf-8')).get('matrix')
        self.turntable_mapping_matrix = (np.asarray(tt_mat, dtype=float) if tt_mat is not None else None)
        self._turntable_detector = turntable_detector
        self.home_works = set(self.settings.get('home_works', sorted(HOME_FINE_TUNE_WORKS)))
        self.reference_ring2_px = tuple(float(v) for v in self.settings.get('reference_ring2_px', (685.0, 560.0)))
        reference_path = self.settings.get('visual_reference_path')
        self.visual_references = _load_visual_references(reference_path) if reference_path else None
        # A station may explicitly share a reference until its own is calibrated.
        self.visual_reference_fallbacks = dict(self.settings.get('visual_reference_fallbacks', {}))
        self.allow_partial_rings = bool(self.settings.get('allow_partial_rings', True))
        self.stack_color_switch_timeout_s = float(self.settings.get('stack_color_switch_timeout_s', 1.2))
        raw_stack_ref = self.settings.get('stack_reference_px')
        self.stack_reference_px = ({str(k): [float(v[0]), float(v[1])] for k, v in raw_stack_ref.items()}
                                   if isinstance(raw_stack_ref, dict) else None)
        # Older commissioned station targets can coexist with a new per-station reference.
        self.legacy_visual_works = set(self.settings.get('legacy_visual_works', ()))
        self.visual_tolerance_mm = float(self.settings.get('visual_tolerance_mm', 3.5))
        self.visual_yaw_enabled = bool(self.settings.get('visual_yaw_enabled', False))
        self.visual_yaw_tolerance_deg = float(self.settings.get('visual_yaw_tolerance_deg', 0.5))
        self.visual_max_yaw_deg = float(self.settings.get('visual_max_yaw_deg', 6.0))
        self.visual_yaw_sign = float(self.settings.get('visual_yaw_sign', 1.0))
        self.visual_reset_odometry = self.settings.get('visual_reset_odometry', True)
        if type(self.visual_reset_odometry) is not bool:
            raise ValueError('visual_reset_odometry must be boolean')
        self.home_tolerance_mm = float(self.settings.get('home_tolerance_mm', 15.0))
        self.home_yaw_tolerance_deg = float(self.settings.get('home_yaw_tolerance_deg', 1.5))
        self.max_step_mm = float(self.settings.get('max_step_mm', 145.0))
        self.max_yaw_deg = float(self.settings.get('max_yaw_deg', 12.0))
        self.max_attempts = int(self.settings.get('max_attempts', 3))
        self.move_timeout_s = float(self.settings.get('move_timeout_s', 12.0))
        self.legacy_grace_s = float(self.settings.get('legacy_grace_s', 0.45))
        self.observe_timeout_s = float(self.settings.get('observe_timeout_s', 4.0))
        self.arm_prepare_timeout_s = float(self.settings.get('arm_prepare_timeout_s', 12.0))
        self.settle_after_move_s = float(self.settings.get('settle_after_move_s', 0.20))
        self.arrival_tolerance_mm = float(self.settings.get('arrival_tolerance_mm', 150.0))
        # 多帧中值确认参数：大偏差（>20mm）用 2 帧快速拉近，小偏差/回锚用 3 帧严中值
        self.visual_confirm_frames = max(1, int(self.settings.get('visual_confirm_frames', 3)))
        self.visual_confirm_span_s = float(self.settings.get('visual_confirm_span_s', 0.12))
        self.visual_max_jitter_px = float(self.settings.get('visual_max_jitter_px', 2.5))
        self.visual_coarse_confirm_frames = max(
            1, min(self.visual_confirm_frames, int(self.settings.get('visual_coarse_confirm_frames', 2)))
        )
        self.visual_coarse_error_mm = float(self.settings.get('visual_coarse_error_mm', 20.0))
        self.visual_coarse_confirm_span_s = float(
            self.settings.get('visual_coarse_confirm_span_s', min(self.visual_confirm_span_s, 0.06))
        )

        # 相机世界坐标系(云台原点伸出+wx朝车体正右侧-Y、+wy朝车尾-X)到车体(dx_forward, dy_left)的默认映射：
        # dx_body = -dw_y, dy_body = -dw_x，即 swap_xy=True, sign_x=-1.0, sign_y=-1.0
        self.vision_swap_xy = bool(self.settings.get('vision_swap_xy', True))
        self.vision_sign_x = float(self.settings.get('vision_sign_x', -1.0))
        self.vision_sign_y = float(self.settings.get('vision_sign_y', -1.0))
        self.lidar_min_range_m = float(self.settings.get('lidar_min_range_m', 0.22))
        self.lidar_max_range_m = float(self.settings.get('lidar_max_range_m', 2.2))

        if origin_model is not None:
            self.origin_model = origin_model
        else:
            model_path = self.settings.get('origin_model_path')
            if model_path:
                self.origin_model = load_origin_model(Path(model_path))
            else:
                default_model = Path(__file__).resolve().parents[1] / 'config/arm_ring_origin_model.json'
                self.origin_model = load_origin_model(default_model) if default_model.exists() else None

        self.home_templates = dict(home_templates or {})
        tpl_path = self.settings.get('home_lidar_template_path')
        if not self.home_templates and tpl_path and Path(tpl_path).exists():
            raw = json.loads(Path(tpl_path).read_text(encoding='utf-8'))
            for zone_key, entry in (raw.get('zones') or {}).items():
                pts = entry.get('points_xy_m') or []
                if pts:
                    self.home_templates[int(zone_key)] = np.asarray(pts, dtype=float)

        self._active = None

    def handles(self, work_id):
        if (work_id in self.visual_works or work_id in self.stack_visual_works) and self.origin_model is not None:
            return True
        if (self.turntable_coarse_enabled and work_id in self.turntable_coarse_works
                and self.origin_model is not None):
            return True
        if work_id in self.home_works and self.start_zone in self.home_templates:
            return True
        return False

    def start(self, status, qr_result=None):
        work_id = status['work_id']
        if work_id in self.visual_works:
            mode = 'visual_ring2'
        elif work_id in self.stack_visual_works:
            mode = 'visual_stack_material'
        elif self.turntable_coarse_enabled and work_id in self.turntable_coarse_works:
            mode = 'visual_turntable_coarse'
        else:
            mode = 'home_lidar_icp'
        now = self.clock()
        stack_candidates = (
            stack_target_colors_from_task(qr_result, route_id=status.get('route_id'))
            if mode == 'visual_stack_material' else None
        )
        turntable_allowed_colors = None
        if mode == 'visual_turntable_coarse' and isinstance(qr_result, dict) and qr_result.get('confirmed') is True:
            if qr_result.get('route_id') in (None, status.get('route_id')):
                raw_qr = qr_result.get('raw') or qr_result.get('text')
                if isinstance(raw_qr, str) and raw_qr.strip():
                    try:
                        parsed = parse_competition_task(raw_qr)
                        grp = parsed.group1 if work_id == 102 else parsed.group3
                        turntable_allowed_colors = {int(c) for c in grp}
                    except ValueError:
                        pass
        self._active = dict(
            route_id=status['route_id'],
            point_index=status['point_index'],
            work_id=work_id,
            mode=mode,
            attempts=0,
            waiting_motion=False,
            saw_phase7=False,
            sent_at=0.0,
            started_at=now,
            observe_since=None,
            settle_until=0.0,
            visual_samples=[],
            last_vision_seq=None,
            locked_ring_number=None,
            turntable_blind_steps=0,
            turntable_coarse_moved=False,
            turntable_allowed_colors=turntable_allowed_colors,
            turntable_samples=[],
            turntable_last_seen_at=None,
            stack_candidates=stack_candidates,
            stack_candidate_idx=0,
            stack_color_selected=None,
            stack_candidate_since=None,
            history=[],
        )
        self.emit(event='CHASSIS_FINETUNE_START', mode=mode, work_id=work_id,
                  point_index=status['point_index'],
                  stack_candidates=stack_candidates if mode == 'visual_stack_material' else None)

    def resolve_visual_reference(self, station):
        if self.visual_references is None or station is None:
            return None, None
        if station in self.visual_references:
            return self.visual_references[station], station
        fallback = self.visual_reference_fallbacks.get(station)
        if fallback and fallback in self.visual_references:
            return self.visual_references[fallback], fallback
        return None, None

    def _compute_visual_delta(self, act):
        station = VISUAL_STATIONS.get(act['work_id'])
        reference, reference_station = self.resolve_visual_reference(station)
        if (self.visual_references is not None and reference is None
                and act['work_id'] not in self.legacy_visual_works):
            return None, dict(reason='visual_reference_missing', station=station)
        state = self.fetch_vision()
        if reference is None:
            px, source = extract_center_ring_px(
                state,
                acquired_not_before_s=act['observe_since'],
                require_position_id=True,
            )
            sample = None if px is None else (px, self.reference_ring2_px)
        else:
            sample, source = _reference_sample(
                state,
                reference,
                act['observe_since'],
                allow_partial_rings=self.allow_partial_rings,
                preferred_number=act.get('locked_ring_number'),
            )
        obs = (state or {}).get('ring_observation') or {}
        seq = (obs.get('session_id'), obs.get('capture_epoch'), obs.get('source_sequence'))
        stamp = obs.get('acquired_monotonic_s')
        samples = act['visual_samples']
        if sample is None:
            samples.clear()
            act['last_vision_seq'] = seq
            return None, dict(reason=source)
        if seq == act['last_vision_seq']:
            return None, dict(reason='waiting_new_frame', collected=len(samples))
        if samples and (source != samples[-1][2] or seq[:2] != act['last_vision_seq'][:2]):
            samples.clear()
        act['last_vision_seq'] = seq
        pixel, reference_px = sample
        yaw_deg, yaw_pair = (
            self._estimate_ring_line_yaw_deg(state, reference)
            if self.visual_yaw_enabled else (None, None)
        )
        samples.append((float(stamp), pixel, source, yaw_deg))
        extra_meta = dict(ring_source=source, station=station)
        if reference_station is not None:
            extra_meta['reference_station'] = reference_station
        if yaw_pair is not None:
            extra_meta['yaw_pair'] = yaw_pair
        return self._confirm_visual_samples(samples, reference_px, extra_meta)

    def _estimate_ring_line_yaw_deg(self, state, reference):
        """利用当前帧中任意 2 个唯一编号圆环的连线方向，与基准方向对比估计车身航向偏角。"""
        rings = (state or {}).get('rings') or []
        numbered = {1: [], 2: [], 3: []}
        for ring in rings:
            cx, cy = ring.get('center_x'), ring.get('center_y')
            if type(cx) not in (int, float) or type(cy) not in (int, float) or not (math.isfinite(cx) and math.isfinite(cy)):
                continue
            pid = ring.get('position_id')
            if ring.get('position_status') == 'candidate' and type(pid) is int and pid in numbered:
                numbered[pid].append((float(cx), float(cy)))
        ref_rings = (reference or {}).get('rings_px') or {}
        for a, b in ((1, 3), (1, 2), (2, 3)):
            if len(numbered[a]) == 1 and len(numbered[b]) == 1:
                v_obs = self._pixel_to_body_delta(numbered[b][0], numbered[a][0])
                if math.hypot(*v_obs) < 50.0:
                    continue
                if str(a) in ref_rings and str(b) in ref_rings:
                    v_ref = self._pixel_to_body_delta(ref_rings[str(b)], ref_rings[str(a)])
                    if math.hypot(*v_ref) < 50.0:
                        continue
                else:
                    # 无工位基准文件时，1→3 号环在车身正对工位时严格沿车体 -X 方向（已由 origin_model 消除相机安装偏角）
                    v_ref = (-1.0, 0.0)
                raw_yaw = _wrap_deg(
                    math.degrees(math.atan2(v_obs[1], v_obs[0]) - math.atan2(v_ref[1], v_ref[0]))
                ) * self.visual_yaw_sign
                if abs(raw_yaw) > max(15.0, self.visual_max_yaw_deg * 2.5):
                    return None, None
                return raw_yaw, f'{a}-{b}'
        return None, None

    def _pixel_to_body_delta(self, pixel_xy, reference_px):
        dw = self.origin_model.predict_world(pixel_xy) - self.origin_model.predict_world(reference_px)
        raw_x, raw_y = (float(dw[1]), float(dw[0])) if self.vision_swap_xy else (float(dw[0]), float(dw[1]))
        return self.vision_sign_x * raw_x, self.vision_sign_y * raw_y

    def _confirm_visual_samples(self, samples, reference_px, extra_meta):
        if len(samples) > self.visual_confirm_frames:
            samples.pop(0)
        pts = np.asarray([s[1] for s in samples], dtype=float)
        span_s = samples[-1][0] - samples[0][0] if len(samples) > 1 else 0.0
        jitter_px = float(np.ptp(pts, axis=0).max()) if len(pts) > 1 else 0.0
        yaw_vals = [float(s[3]) for s in samples if len(s) > 3 and s[3] is not None]
        dyaw_deg = float(np.median(yaw_vals)) if (self.visual_yaw_enabled and yaw_vals) else 0.0

        if len(samples) < self.visual_confirm_frames:
            if (self.visual_coarse_confirm_frames < self.visual_confirm_frames
                    and self.visual_coarse_error_mm > 0
                    and len(samples) >= self.visual_coarse_confirm_frames
                    and span_s >= self.visual_coarse_confirm_span_s
                    and jitter_px <= self.visual_max_jitter_px):
                med_px = np.median(pts, axis=0)
                dx_mm, dy_mm = self._pixel_to_body_delta(med_px, reference_px)
                if math.hypot(dx_mm, dy_mm) > self.visual_coarse_error_mm:
                    meta = dict(
                        extra_meta,
                        pixel=med_px.round(2).tolist(),
                        confirm_frames=len(samples),
                        confirm_mode='coarse',
                        jitter_px=round(jitter_px, 2),
                    )
                    if yaw_vals:
                        meta['yaw_deg'] = round(dyaw_deg, 3)
                    return (dx_mm, dy_mm, dyaw_deg), meta
            return None, dict(reason='confirming_frames', collected=len(samples), required=self.visual_confirm_frames)

        if self.visual_confirm_frames > 1 and (span_s < self.visual_confirm_span_s or jitter_px > self.visual_max_jitter_px):
            return None, dict(reason='confirming_stability', span_s=round(span_s, 3), jitter_px=round(jitter_px, 2))
        med_px = np.median(pts, axis=0)
        dx_mm, dy_mm = self._pixel_to_body_delta(med_px, reference_px)
        meta = dict(
            extra_meta,
            pixel=med_px.round(2).tolist(),
            confirm_frames=len(samples),
            confirm_mode='fine',
            jitter_px=round(jitter_px, 2),
        )
        if yaw_vals:
            meta['yaw_deg'] = round(dyaw_deg, 3)
        return (dx_mm, dy_mm, dyaw_deg), meta

    def _compute_stack_material_delta(self, act):
        """第二轮暂存区 (107)：按前两组任务码锁定 2→1→3 号环上的物料，用圆顶椭圆中心或残弧提示对齐。"""
        station = STACK_VISUAL_STATIONS.get(act['work_id'], 'storage')
        reference, reference_station = self.resolve_visual_reference(station)
        candidates = act.get('stack_candidates') or []
        if not candidates:
            return None, dict(reason='missing_qr_task_code', station=station)
        now = self.clock()
        pos_id, color_id = candidates[act['stack_candidate_idx']]
        if self.stack_reference_px and str(pos_id) in self.stack_reference_px:
            reference_px = self.stack_reference_px[str(pos_id)]
        elif reference is not None:
            reference_px = reference['rings_px'][str(pos_id)]
        elif pos_id == 2:
            reference_px = self.reference_ring2_px
        else:
            return None, dict(reason='visual_reference_missing', station=station, position_id=pos_id)

        if act['stack_color_selected'] != color_id:
            self.select_material_color(color_id)
            act['stack_color_selected'] = color_id
            act['stack_candidate_since'] = now
            act['observe_since'] = now
            act['visual_samples'].clear()
            act['last_vision_seq'] = None
            return None, dict(reason='switching_material_color', position_id=pos_id, color_id=color_id)

        state = self.fetch_vision()
        if reference is not None:
            preview = (state or {}).get('preview') or {}
            size = [preview.get('source_width'), preview.get('source_height')]
            if size != reference['resolution'] or (state or {}).get('camera_source') != reference['camera_source']:
                return None, dict(reason='visual_reference_camera_mismatch', position_id=pos_id, color_id=color_id)

        obs = (state or {}).get('material_observation') or {}
        if obs.get('valid') is not True:
            act['visual_samples'].clear()
            return None, dict(reason='material_observation_' + str(obs.get('status', 'missing')),
                              position_id=pos_id, color_id=color_id)
        if (state or {}).get('material_search_color') != color_id:
            act['visual_samples'].clear()
            return None, dict(reason='waiting_material_color_switch', position_id=pos_id, color_id=color_id)
        stamp = obs.get('acquired_monotonic_s')
        src_seq = obs.get('source_sequence')
        if (type(stamp) not in (int, float) or not math.isfinite(stamp)
                or stamp < act['observe_since'] or not src_seq):
            return None, dict(reason='material_frame_not_fresh', position_id=pos_id, color_id=color_id)

        seq = (obs.get('session_id'), obs.get('capture_epoch'), src_seq)
        materials = (state or {}).get('materials') or []
        pixel = None
        source = None
        if (len(materials) == 1 and materials[0].get('color_id') == color_id
                and materials[0].get('point_kind') == 'top_face_ellipse_center'):
            cx, cy = materials[0].get('center_x'), materials[0].get('center_y')
            if type(cx) in (int, float) and type(cy) in (int, float) and math.isfinite(cx) and math.isfinite(cy):
                pixel = (float(cx), float(cy))
                source = f'material_top_face_pos_{pos_id}_color_{color_id}'
        elif self.allow_partial_rings:
            hint = (state or {}).get('material_view_hint')
            if (isinstance(hint, dict) and hint.get('color_id') == color_id
                    and hint.get('source_sequence') == src_seq):
                hp = hint.get('pixel')
                if (isinstance(hp, (list, tuple)) and len(hp) == 2
                        and all(type(v) in (int, float) and math.isfinite(v) for v in hp)):
                    pixel = (float(hp[0]), float(hp[1]))
                    source = f'material_rim_hint_pos_{pos_id}_color_{color_id}'

        samples = act['visual_samples']
        if pixel is None:
            samples.clear()
            act['last_vision_seq'] = seq
            since = act['stack_candidate_since'] if act['stack_candidate_since'] is not None else act['observe_since']
            if (now - since >= self.stack_color_switch_timeout_s
                    and act['stack_candidate_idx'] + 1 < len(candidates)):
                act['stack_candidate_idx'] += 1
                act['stack_color_selected'] = None
                return None, dict(reason='fallback_next_stack_position',
                                  tried_position=pos_id, tried_color=color_id)
            return None, dict(
                reason=(state or {}).get('material_localization_status') or 'material_not_found',
                position_id=pos_id, color_id=color_id,
            )

        if seq == act['last_vision_seq']:
            return None, dict(reason='waiting_new_frame', collected=len(samples))
        if samples and (source != samples[-1][2] or seq[:2] != act['last_vision_seq'][:2]):
            samples.clear()
        act['last_vision_seq'] = seq
        samples.append((float(stamp), pixel, source))
        extra_meta = dict(
            ring_source=source,
            station=station,
            position_id=pos_id,
            color_id=color_id,
        )
        if reference_station is not None:
            extra_meta['reference_station'] = reference_station
        return self._confirm_visual_samples(samples, reference_px, extra_meta)

    def _get_turntable_detector(self):
        if self._turntable_detector is None:
            from pi_vision.detectors.hsv_material_detector import HSVMaterialDetector
            from pi_vision.hsv_profile import load_profile, validate_profile
            hsv_path = self.settings.get('turntable_hsv_profile_path')
            profile = load_profile(Path(hsv_path)) if hsv_path and Path(hsv_path).exists() else validate_profile(None)
            self._turntable_detector = HSVMaterialDetector(center_method='centroid', profile=profile)
        return self._turntable_detector

    def _turntable_pixel_to_body_delta(self, pixel_xy, reference_px):
        if self.turntable_mapping_matrix is not None:
            err = np.asarray(pixel_xy, dtype=float) - np.asarray(reference_px, dtype=float)
            radial_mm, tangent_mm = self.turntable_mapping_matrix @ err
            raw_x, raw_y = (float(tangent_mm), float(radial_mm)) if self.vision_swap_xy else (float(radial_mm), float(tangent_mm))
            return self.vision_sign_x * raw_x, self.vision_sign_y * raw_y
        return self._pixel_to_body_delta(pixel_xy, reference_px)

    def _snapshot_turntable_material_delta(self, act=None):
        """原料区 102/105 粗定位：缩放回原图分辨率、按任务色过滤、锁定底部最靠中线且多帧停稳的物料，防止跟着移动/侧边物料跑偏。"""
        now = self.clock()
        frame = self.fetch_frame_bgr()
        if frame is None:
            return None, dict(reason='turntable_frame_unavailable')
        h, w = frame.shape[:2]
        if h <= 0 or w <= 0:
            return None, dict(reason='turntable_frame_unavailable')
        src_w, src_h = (tuple(self.origin_model.resolution)
                        if self.origin_model is not None and getattr(self.origin_model, 'resolution', None)
                        else self.turntable_source_resolution)
        sx, sy = float(src_w) / float(w), float(src_h) / float(h)
        materials = self._get_turntable_detector().detect(frame)
        allowed = (act or {}).get('turntable_allowed_colors')
        if allowed:
            materials = [m for m in materials if int(m.color_id) in allowed]
        if not materials:
            if act is not None:
                act['turntable_samples'].clear()
            return None, dict(reason='no_turntable_material_visible', allowed_colors=sorted(allowed) if allowed else None)
        if act is not None:
            act['turntable_last_seen_at'] = now
        scaled = [(m, float(m.center_x) * sx, float(m.center_y) * sy) for m in materials]
        ref_x, ref_y = self.turntable_reference_px
        max_y = max(py for _, _, py in scaled)
        bottom_band = [item for item in scaled if item[2] >= max_y - self.turntable_bottom_band_px]
        best_m, px, py = min(bottom_band, key=lambda item: (abs(item[1] - ref_x), -item[2]))
        color_id = int(best_m.color_id)

        if act is not None and self.turntable_confirm_frames > 1:
            samples = act['turntable_samples']
            if samples and (samples[-1][0] != color_id or math.hypot(px - samples[-1][2], py - samples[-1][3]) > 40.0):
                samples.clear()
            samples.append((color_id, now, px, py))
            if len(samples) > self.turntable_confirm_frames:
                samples.pop(0)
            if len(samples) < self.turntable_confirm_frames:
                return None, dict(
                    reason='turntable_confirming_still', color_id=color_id,
                    collected=len(samples), required=self.turntable_confirm_frames,
                    pixel=[round(px, 2), round(py, 2)],
                )
            pts = np.asarray([[s[2], s[3]] for s in samples], dtype=float)
            span_s = samples[-1][1] - samples[0][1]
            jitter_px = float(np.ptp(pts, axis=0).max())
            if span_s < self.turntable_confirm_span_s or jitter_px > self.turntable_max_still_jitter_px:
                return None, dict(
                    reason='turntable_waiting_still', color_id=color_id,
                    span_s=round(span_s, 3), jitter_px=round(jitter_px, 2),
                    pixel=[round(px, 2), round(py, 2)],
                )
            med_px = np.median(pts, axis=0)
            px, py = float(med_px[0]), float(med_px[1])
            confirm_meta = dict(confirm_frames=len(samples), jitter_px=round(jitter_px, 2))
        else:
            confirm_meta = dict(confirm_frames=1, jitter_px=0.0)

        pixel = (px, py)
        dx_mm, dy_mm = self._turntable_pixel_to_body_delta(pixel, self.turntable_reference_px)
        meta = dict(
            ring_source=f'turntable_snapshot_color_{color_id}',
            selection='bottom_most_still_center',
            scale_source='arm_mapping' if self.turntable_mapping_matrix is not None else 'origin_model',
            frame_size=[int(w), int(h)],
            source_size=[int(src_w), int(src_h)],
            color_id=color_id,
            pixel=[round(px, 2), round(py, 2)],
            reference_px=[round(ref_x, 2), round(ref_y, 2)],
            max_y_px=round(max_y, 2),
            detected_count=len(materials),
            **confirm_meta,
        )
        return (dx_mm, dy_mm, 0.0), meta

    def _compute_home_lidar_delta(self):
        template = self.home_templates.get(self.start_zone)
        if template is None:
            return None, dict(reason='no_home_template')
        state = self.fetch_lidar()
        cur_xy = extract_lidar_xy_m(
            state, min_range_m=self.lidar_min_range_m, max_range_m=self.lidar_max_range_m
        )
        if cur_xy is None:
            return None, dict(reason='no_valid_lidar_scan')
        aligned = align_lidar_2d_icp(cur_xy, template)
        if aligned is None:
            return None, dict(reason='icp_failed')
        dx_mm, dy_mm, dyaw_deg, stats = aligned
        return (dx_mm, dy_mm, dyaw_deg), stats

    def poll(self, status):
        """非阻塞轮询：返回 None 表示仍在微调，返回 dict 表示本工位底盘微调结束。"""
        act = self._active
        if act is None:
            return dict(status='skipped', reason='not_started')
        now = self.clock()
        is_turntable = act['mode'] == 'visual_turntable_coarse'
        is_visual = act['mode'] in ('visual_ring2', 'visual_stack_material', 'visual_turntable_coarse')

        if act['mode'] == 'visual_stack_material' and not act['stack_candidates']:
            result = dict(
                mode=act['mode'], work_id=act['work_id'], point_index=act['point_index'],
                status='skipped_no_task_code', attempts=act['attempts'], history=act['history'],
                meta=dict(reason='missing_qr_task_code'),
            )
            self._active = None
            self.emit(event='CHASSIS_FINETUNE_DONE', **result)
            return result

        if act['waiting_motion']:
            if status['phase'] == FINE_TUNE_PHASE:
                act['saw_phase7'] = True
                if now - act['sent_at'] > self.move_timeout_s:
                    raise TimeoutError(f'底盘微调超时 (work_id={act["work_id"]})')
                return None
            if status['phase'] == 4:
                if act['saw_phase7']:
                    act['waiting_motion'] = False
                    act['observe_since'] = None
                    act['visual_samples'].clear()
                    act['last_vision_seq'] = None
                    if is_turntable and act['turntable_coarse_moved']:
                        result = dict(
                            mode=act['mode'], work_id=act['work_id'], point_index=act['point_index'],
                            status='coarse_adjusted', attempts=act['attempts'], history=act['history'],
                        )
                        self._active = None
                        self.emit(event='CHASSIS_FINETUNE_DONE', **result)
                        return result
                    if act['mode'] == 'visual_stack_material':
                        act['stack_candidate_idx'] = 0
                        act['stack_candidate_since'] = None
                    act['settle_until'] = now + self.settle_after_move_s
                    return None
                elif now - act['sent_at'] >= self.legacy_grace_s:
                    # 旧版电控未进入 phase=7，平滑放行不阻塞全程测试
                    result = dict(
                        mode=act['mode'], work_id=act['work_id'], point_index=act['point_index'],
                        status='legacy_firmware_passthrough', attempts=act['attempts'],
                        history=act['history'],
                    )
                    self._active = None
                    self.emit(event='CHASSIS_FINETUNE_DONE', **result)
                    return result
                else:
                    return None
            else:
                return None

        if now < act['settle_until']:
            return None

        if not is_visual and act['attempts'] >= self.max_attempts:
            result = dict(
                mode=act['mode'], work_id=act['work_id'], point_index=act['point_index'],
                status='max_attempts_reached', attempts=act['attempts'], history=act['history'],
            )
            self._active = None
            self.emit(event='CHASSIS_FINETUNE_DONE', **result)
            return result

        # 仅只读检查云台状态（绝不下发任何云台动作指令）：若电控正在 PREPARING 则稍候
        if is_visual and hasattr(self.client, 'arm_status'):
            arm = self.client.arm_status()
            if self.visual_references is not None:
                offsets = (arm.get('z_cdeg'), arm.get('yaw_cdeg'), arm.get('reach_cdeg'))
                limits = (ORIGIN_Z_TOLERANCE_CDEG, ORIGIN_HORIZONTAL_TOLERANCE_CDEG, ORIGIN_HORIZONTAL_TOLERANCE_CDEG)
                if (arm.get('state_name') != 'WAIT_VISION' or not arm.get('origins_valid') or arm.get('fault') != 0
                        or any(arm.get(key) != act[key] for key in ('route_id', 'point_index', 'work_id'))
                        or any(not isinstance(p, (int, float)) or not abs(p) <= limit
                               for p, limit in zip(offsets, limits))):
                    act['visual_samples'].clear()
                    act['observe_since'] = None
                    if now - act['started_at'] < self.arm_prepare_timeout_s:
                        return None
                    result = dict(mode=act['mode'], work_id=act['work_id'], point_index=act['point_index'],
                                  status='skipped_no_observation', attempts=act['attempts'], history=act['history'],
                                  meta=dict(reason='arm_photo_origin_unconfirmed'))
                    self._active = None
                    self.emit(event='CHASSIS_FINETUNE_DONE', **result)
                    return result
            if arm.get('state_name') == 'PREPARING':
                if now - act['started_at'] < self.arm_prepare_timeout_s:
                    return None

        if act['observe_since'] is None:
            act['observe_since'] = now
            act['visual_samples'].clear()
            act['last_vision_seq'] = None

        try:
            if act['mode'] == 'visual_ring2':
                delta, meta = self._compute_visual_delta(act)
                tol_mm = self.visual_tolerance_mm
                tol_yaw = self.visual_yaw_tolerance_deg if self.visual_yaw_enabled else 999.0
            elif act['mode'] == 'visual_stack_material':
                delta, meta = self._compute_stack_material_delta(act)
                tol_mm, tol_yaw = self.visual_tolerance_mm, 999.0
            elif is_turntable:
                delta, meta = self._snapshot_turntable_material_delta(act)
                tol_mm, tol_yaw = self.turntable_coarse_tolerance_mm, 999.0
            else:
                delta, meta = self._compute_home_lidar_delta()
                tol_mm, tol_yaw = self.home_tolerance_mm, self.home_yaw_tolerance_deg
        except OSError as exc:
            delta, meta = None, dict(reason=f'sensor_unreachable:{exc}')
            tol_mm, tol_yaw = (self.turntable_coarse_tolerance_mm if is_turntable else self.visual_tolerance_mm), 999.0

        if delta is None:
            waiting_still = is_turntable and str(meta.get('reason', '')).startswith('turntable_')
            if waiting_still:
                if now - act['observe_since'] < self.turntable_wait_still_timeout_s:
                    return None
            else:
                obs_limit = self.turntable_observe_timeout_s if is_turntable else self.observe_timeout_s
                if now - act['observe_since'] < obs_limit:
                    return None
            if (is_turntable and not waiting_still
                    and meta.get('reason') == 'no_turntable_material_visible'
                    and act['turntable_blind_steps'] < self.turntable_max_blind_steps):
                act['turntable_blind_steps'] += 1
                act['attempts'] += 1
                step_y = round(self.turntable_blind_step_mm)
                self.client.vision(
                    act['route_id'], act['point_index'], act['work_id'],
                    dx_mm=0, dy_mm=step_y, dyaw_deg=0.0, confidence=800,
                )
                act['waiting_motion'] = True
                act['saw_phase7'] = False
                act['sent_at'] = now
                act['turntable_samples'].clear()
                act['history'].append(dict(
                    attempt=act['attempts'], dx_mm=0.0, dy_mm=float(step_y), dyaw_deg=0.0,
                    action='turntable_blind_approach', meta=meta,
                ))
                self.emit(event='CHASSIS_FINETUNE_SENT', work_id=act['work_id'],
                          attempt=act['attempts'], dx_mm=0.0, dy_mm=float(step_y), dyaw_deg=0.0,
                          reason='turntable_blind_approach')
                return None
            result = dict(
                mode=act['mode'], work_id=act['work_id'], point_index=act['point_index'],
                status='skipped_no_observation', attempts=act['attempts'],
                meta=meta, history=act['history'],
            )
            self._active = None
            self.emit(event='CHASSIS_FINETUNE_DONE', **result)
            return result

        dx_mm, dy_mm, dyaw_deg = delta
        norm_mm = math.hypot(dx_mm, dy_mm)
        in_tol = ((abs(dx_mm) <= self.turntable_x_deadband_mm and abs(dy_mm) <= self.turntable_y_tolerance_mm)
                  if is_turntable else (norm_mm <= tol_mm and abs(dyaw_deg) <= tol_yaw))
        if in_tol:
            source = str(meta.get('ring_source', ''))
            confirmed_source = source.startswith('position_') or source.startswith('material_top_face_')
            reset = (not is_turntable) and (not is_visual or (self.visual_reset_odometry and confirmed_source))
            if reset:
                self.client.vision(
                    act['route_id'], act['point_index'], act['work_id'],
                    dx_mm=0.0, dy_mm=0.0, dyaw_deg=0.0, confidence=1000,
                )
            act['history'].append(dict(
                attempt=act['attempts'], dx_mm=round(dx_mm, 2), dy_mm=round(dy_mm, 2),
                dyaw_deg=round(dyaw_deg, 2),
                action='reset_odom_only' if reset else ('turntable_in_range' if is_turntable else 'aligned_without_odom_reset'),
                meta=meta,
            ))
            result = dict(
                mode=act['mode'], work_id=act['work_id'], point_index=act['point_index'],
                status='aligned_in_range' if is_turntable else 'aligned',
                attempts=act['attempts'], history=act['history'],
            )
            self._active = None
            self.emit(event='CHASSIS_FINETUNE_DONE', **result)
            return result
        if is_turntable:
            if abs(dx_mm) <= self.turntable_x_deadband_mm:
                dx_mm = 0.0
            if abs(dy_mm) <= self.turntable_y_tolerance_mm:
                dy_mm = 0.0
            cap = min(self.max_step_mm, self.turntable_max_step_mm)
            dx_mm = max(-cap, min(cap, dx_mm))
            dy_mm = max(-cap, min(cap, dy_mm))
            act['turntable_coarse_moved'] = True

        if is_visual and act['history']:
            prev = act['history'][-1]
            if prev.get('action') == 'sent_vision_finetune':
                stalled = []
                for axis, prev_val, cur_val in (('x', prev['dx_mm'], dx_mm), ('y', prev['dy_mm'], dy_mm)):
                    if (abs(prev_val) >= 15.0 and prev_val * cur_val > 0
                            and abs(prev_val - cur_val) <= max(3.0, 0.15 * abs(prev_val))):
                        stalled.append(axis)
                if stalled:
                    meta = dict(meta, stalled_axes=stalled)
                    unaligned_axes = [a for a, v in (('x', dx_mm), ('y', dy_mm)) if abs(v) > tol_mm]
                    if unaligned_axes and all(a in stalled for a in unaligned_axes):
                        result = dict(
                            mode=act['mode'], work_id=act['work_id'], point_index=act['point_index'],
                            status='controller_axis_stalled', attempts=act['attempts'], history=act['history'],
                            dx_mm=round(dx_mm, 2), dy_mm=round(dy_mm, 2), meta=meta,
                        )
                        self._active = None
                        self.emit(event='CHASSIS_FINETUNE_DONE', **result)
                        return result

        if is_visual and act['attempts'] >= self.max_attempts:
            result = dict(
                mode=act['mode'], work_id=act['work_id'], point_index=act['point_index'],
                status='max_attempts_reached', attempts=act['attempts'], history=act['history'],
                dx_mm=round(dx_mm, 2), dy_mm=round(dy_mm, 2), meta=meta,
            )
            self._active = None
            self.emit(event='CHASSIS_FINETUNE_DONE', **result)
            return result

        if (not is_visual and (abs(dx_mm) > self.max_step_mm or abs(dy_mm) > self.max_step_mm
                               or abs(dyaw_deg) > self.max_yaw_deg)):
            result = dict(
                mode=act['mode'], work_id=act['work_id'], point_index=act['point_index'],
                status='skipped_out_of_safety_limit', attempts=act['attempts'],
                dx_mm=round(dx_mm, 2), dy_mm=round(dy_mm, 2), dyaw_deg=round(dyaw_deg, 2),
                meta=meta, history=act['history'],
            )
            self._active = None
            self.emit(event='CHASSIS_FINETUNE_DONE', **result)
            return result

        if act['mode'] == 'visual_ring2':
            if not self.visual_yaw_enabled or abs(dyaw_deg) <= self.visual_yaw_tolerance_deg:
                dyaw_deg = 0.0
            else:
                dyaw_deg = max(-self.visual_max_yaw_deg, min(self.visual_max_yaw_deg, dyaw_deg))

        act['attempts'] += 1
        self.client.vision(
            act['route_id'], act['point_index'], act['work_id'],
            dx_mm=round(dx_mm), dy_mm=round(dy_mm), dyaw_deg=round(dyaw_deg, 2),
            confidence=800,
        )
        if act.get('locked_ring_number') is None:
            src_name = str(meta.get('ring_source', ''))
            if src_name in ('position_1', 'position_2', 'position_3'):
                act['locked_ring_number'] = int(src_name.split('_')[1])
        act['waiting_motion'] = True
        act['saw_phase7'] = False
        act['sent_at'] = now
        act['history'].append(dict(
            attempt=act['attempts'], dx_mm=round(dx_mm, 2), dy_mm=round(dy_mm, 2),
            dyaw_deg=round(dyaw_deg, 2), action='sent_vision_finetune', meta=meta,
        ))
        self.emit(event='CHASSIS_FINETUNE_SENT', work_id=act['work_id'],
                  attempt=act['attempts'], dx_mm=round(dx_mm, 2),
                  dy_mm=round(dy_mm, 2), dyaw_deg=round(dyaw_deg, 2))
        return None


def capture_home_lidar_template(state_url, start_zone, output_path, *, frames=8,
                                min_range_m=0.22, max_range_m=2.2):
    """在车体摆正于启停区理想位置时，采集多帧近场点云保存为启停区模板。"""
    if start_zone not in (1, 2):
        raise ValueError('start_zone 须为 1 或 2')
    collected = []
    last_seq = None
    deadline = time.monotonic() + 15.0
    while len(collected) < frames and time.monotonic() < deadline:
        state = _http_get_json(state_url)
        seq = (state.get('frame') or {}).get('seq')
        if seq == last_seq:
            time.sleep(0.05)
            continue
        pts = extract_lidar_xy_m(state, min_range_m=min_range_m, max_range_m=max_range_m)
        if pts is not None:
            last_seq = seq
            collected.append(pts)
        time.sleep(0.05)
    if not collected:
        raise RuntimeError('未能从雷达服务采集到有效近场点云')
    merged = np.vstack(collected)
    # 1 cm 网格体素平均去重，生成干净稳定的参考点云
    keys = np.round(merged * 100.0).astype(int)
    uniq, inv = np.unique(keys, axis=0, return_inverse=True)
    averaged = np.zeros((len(uniq), 2), dtype=float)
    counts = np.bincount(inv)
    np.add.at(averaged, inv, merged)
    averaged /= counts[:, None]
    # 仅保留在至少 3 帧中重复出现的静止点
    stable = averaged[counts >= min(3, len(collected))]
    if len(stable) < 20:
        stable = averaged

    output_path = Path(output_path)
    existing = json.loads(output_path.read_text(encoding='utf-8')) if output_path.exists() else {'schema_version': 1, 'zones': {}}
    existing.setdefault('zones', {})[str(start_zone)] = dict(
        captured_unix_s=time.time(),
        frames=len(collected),
        min_range_m=min_range_m,
        max_range_m=max_range_m,
        point_count=int(len(stable)),
        points_xy_m=[[round(float(x), 4), round(float(y), 4)] for x, y in stable],
    )
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(json.dumps(existing, indent=2, ensure_ascii=False) + '\n', encoding='utf-8')
    return output_path, int(len(stable))


def main():
    parser = argparse.ArgumentParser(description='底盘启停区雷达点云模板录制工具')
    parser.add_argument('--capture-home-template', action='store_true', help='录制当前位置的启停区理想雷达点云模板')
    parser.add_argument('--start-zone', type=int, choices=(1, 2), required=True, help='启停区编号 1 或 2')
    parser.add_argument('--state-url', default='http://127.0.0.1:8766/state', help='雷达 /state HTTP 地址')
    parser.add_argument('--output', type=Path, default=Path('config/home_lidar_template.local.json'), help='模板输出 JSON 路径')
    parser.add_argument('--frames', type=int, default=8, help='融合帧数（默认 8）')
    args = parser.parse_args()
    if args.capture_home_template:
        path, count = capture_home_lidar_template(args.state_url, args.start_zone, args.output, frames=args.frames)
        print(f'已录制启停区 {args.start_zone} 雷达点云模板：{path}（稳定静止点数 {count}）')


if __name__ == '__main__':
    main()
