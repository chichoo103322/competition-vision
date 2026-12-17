"""独立数字圆环测试。视觉验收与 KEY 启动的云台联调使用同一检测器。"""
import argparse
from collections import deque
from contextlib import ExitStack
import csv
from dataclasses import asdict
import fcntl
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import time
from types import SimpleNamespace

import cv2
import numpy as np

from pi_vision.camera import Camera
from pi_vision.config import load_config
from pi_vision.electrical_link import ElectricalClient
from pi_vision.observation import RingObservationTimeout, confirmation_window_ready
from pi_vision.placement_rings import PlacementRings
from pi_vision.stream import FrameStreamer
from pi_vision.task_confirmation import parse_competition_task
from tools.arm_three_color_trial import ArmTrial, FeedbackLevel, TrialTuning


ORIGIN = [0, 0, 0]
REACH_MM_PER_CDEG = 113.1 / 36000
FIXED_DROP_MM = 100
ARM_Z_MIN_CDEG = -136800  # car_code 98766d6, arm_config.h: 152 mm × 900 cdeg/mm
DEFAULT_PLACE_Z_CDEG = -127800
TRAY_PARK = [0, 0, -19098]


def validate_tray_z_cdeg(name, value):
    if not ARM_Z_MIN_CDEG <= value < 0:
        raise ValueError(f'{name} 超出电控固件允许范围 [{ARM_Z_MIN_CDEG}, 0)，当前 {value}')


def placement_order(positions, task_code, station):
    if positions is not None:
        if station is not None or len(positions) != 3 or set(positions) != set('123'):
            raise ValueError('--positions 须为 1/2/3 的排列，不同时指定 --station')
        return [int(n) for n in positions]
    task = parse_competition_task(task_code)
    if station not in ('batch1', 'batch2-processing'):
        raise ValueError('完整任务码须指定 --station batch1 或 batch2-processing')
    return [int(n) for n in (task.group2 if station == 'batch1' else task.group4)]


def project(matrix, pixel):
    point = matrix @ np.r_[pixel, 1.]
    if not np.isfinite(point).all() or abs(point[2]) < 1e-8:
        raise ValueError('地面映射在此点无效')
    return point[:2] / point[2]


class FloorCalibration:
    """Photo-height pixels to ground offsets from the claw's vertical projection."""

    def __init__(self, config, camera, *, lower, confirmed_downstroke_mm=None):
        if (config.get('camera_source') != camera.source
                or config.get('resolution') != [camera.width, camera.height]
                or config.get('camera_flip') != camera.flip
                or config.get('camera_undistort') is not camera.undistort
                or config.get('photo_z_cdeg') != 0):
            raise ValueError('放置区标定与相机、分辨率或拍照高度不匹配')
        try:
            self.radius = float(config['origin_radius_mm'])
            self.max_yaw = float(config['max_abs_yaw_deg'])
            self.max_reach = float(config['max_retraction_mm'])
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError('请填写实测的原点半径、最大旋转角和最大回缩距离') from exc
        if not (0 < self.radius <= 500 and 0 < self.max_yaw <= 90
                and 0 < self.max_reach <= min(120, self.radius-10)):
            raise ValueError('原点半径或实测工作范围无效')
        self.limit_mm = float(config.get('validation_limit_mm', 1))
        if not 1 <= self.limit_mm <= 3:
            raise ValueError('地面验算门槛须在 1 至 3 mm')
        confirmed_for_trial = confirmed_downstroke_mm == FIXED_DROP_MM
        if lower and self.limit_mm > 1 and not confirmed_for_trial:
            raise ValueError('放宽验算的标定仅供水平对照试验')
        if lower and not confirmed_for_trial and config.get('clear_downstroke_mm') != FIXED_DROP_MM:
            raise ValueError('下降需要确认本场地三个位置的 100 mm 下降行程')
        source, ground = self.points(config['fit_points'], camera, 4)
        check_source, check_ground = self.points(config['check_points'], camera, 1)
        if np.min(np.linalg.norm(check_source[:, None]-source, axis=2)) < 10:
            raise ValueError('验收点必须独立于拟合点，像素距离至少 10')
        self.hull = cv2.convexHull(source.astype(np.float32))
        if cv2.contourArea(self.hull) < 1000:
            raise ValueError('拟合点需要覆盖盘面，不能共线或聚在一处')
        if config.get('calibration_source') == 'encoder_and_ring_motion':
            self.matrix = np.asarray(config.get('projective_matrix'), dtype=float)
        else:
            self.matrix, _ = cv2.findHomography(source, ground, method=0)
        if self.matrix is None or self.matrix.shape != (3, 3) or not np.isfinite(self.matrix).all():
            raise ValueError('无法拟合有效的地面投影')
        # No projection pole may cross the calibrated patch.
        denominators = np.c_[source, np.ones(len(source))] @ self.matrix[2]
        if not (min(denominators) > 1e-8 or max(denominators) < -1e-8):
            raise ValueError('地面映射在标定范围内不连续')
        reference = project(np.linalg.inv(self.matrix), [0, 0])
        self.offset(reference)
        for pixels, offsets in ((source, ground), (check_source, check_ground)):
            mapped = np.array([self.offset(p) for p in pixels])
            if np.linalg.norm(mapped-offsets, axis=1).max() > self.limit_mm:
                raise ValueError(f'地面拟合或独立验收误差超过 {self.limit_mm:g} mm')

    @staticmethod
    def points(rows, camera, minimum):
        values = np.asarray(rows, dtype=float)
        if (values.ndim != 2 or values.shape[1] != 4 or len(values) < minimum
                or not np.isfinite(values).all()):
            raise ValueError('标定点格式为 [原图x, 原图y, 径向mm, 切向mm]')
        source = values[:, :2]
        if (np.any(source < 0) or np.any(source >= [camera.width, camera.height])
                or len(np.unique(source, axis=0)) != len(source)):
            raise ValueError('标定像素超出原图或重复')
        return source, values[:, 2:]

    def offset(self, pixel, *, coarse=False, margin_mm=None):
        distance = cv2.pointPolygonTest(self.hull, tuple(map(float, pixel)), True)
        mapped = project(self.matrix, pixel)
        if distance < -.01:
            if not coarse and margin_mm is None:
                raise ValueError(f'目标超出已标定地面区域 (pixel={np.round(pixel, 1).tolist()}, mapped_mm={np.round(mapped, 1).tolist()})')
            vertices = self.hull.reshape(-1, 2)
            ends = np.roll(vertices, -1, axis=0)
            edges = ends-vertices
            fraction = np.clip(np.sum((np.asarray(pixel)-vertices)*edges, axis=1) /
                               np.sum(edges*edges, axis=1), 0, 1)
            nearest = vertices+fraction[:, None]*edges
            boundary = nearest[np.argmin(np.linalg.norm(nearest-pixel, axis=1))]
            outside_mm = float(np.linalg.norm(mapped-project(self.matrix, boundary)))
            allowed = 2*self.limit_mm if margin_mm is None else float(margin_mm)
            if outside_mm > allowed:
                raise ValueError(
                    f'目标超出已标定地面区域及粗定位误差范围 '
                    f'(pixel={np.round(pixel, 1).tolist()}, mapped_mm={np.round(mapped, 1).tolist()}, '
                    f'outside={outside_mm:.1f}mm > {allowed:.1f}mm)')
        return mapped

    def world_point(self, horizontal, offset):
        yaw, reach = horizontal
        angle = math.radians(yaw/300)
        radial, tangent = offset
        rotation = np.array([[math.cos(angle), -math.sin(angle)],
                             [math.sin(angle), math.cos(angle)]])
        return rotation @ [self.radius+reach*REACH_MM_PER_CDEG+radial, tangent]

    def horizontal_coordinates(self, point):
        return math.degrees(math.atan2(point[1], point[0])), float(np.linalg.norm(point)-self.radius)

    def target(self, point, *, local_correction=False, follow_controller=False, clamp_forward=False):
        yaw, reach = self.horizontal_coordinates(point)
        if follow_controller:
            # 电控伸缩轴上限恒为 0（最远原点），任意正值都会被 STM32 报 BAD_VALUE，统一钳位到 0。
            reach = min(0., reach)
            return [0, round(yaw*300), round(reach/REACH_MM_PER_CDEG)]
        if local_correction:
            # A short correction near an end stop can still improve yaw.
            # Never command outside the stroke, and confirm the residual
            # after arrival before accepting alignment or lowering.
            if -self.max_reach-3.4 <= reach <= 3.4:
                reach = min(0., max(-self.max_reach, reach))
        if clamp_forward:
            reach = min(0., reach)
        if not (-self.max_yaw <= yaw <= self.max_yaw and -self.max_reach <= reach <= 0):
            raise ValueError(f'目标超出已验证行程，旋转 {yaw:.2f}°、伸缩 {reach:.2f} mm')
        return [0, round(yaw*300), round(reach/REACH_MM_PER_CDEG)]


def _trailing_stable_window(samples, wanted, confirm_frames, confirm_span_s, max_jitter_px,
                            *, allow_single_outlier=False):
    """在 samples 尾部寻找最短满足帧数与时间跨度的连续稳定子窗口，避免 2.5s 前的旧跳变帧长期毒化确认。"""
    n_total = len(samples)
    if n_total < confirm_frames:
        return None
    last_stamp = samples[-1][0]
    # 从最新帧向前扩展到刚好满足 confirm_frames 且 span >= confirm_span_s 的最短尾部窗口
    start = n_total - confirm_frames
    while start > 0 and (last_stamp - samples[start][0]) < confirm_span_s:
        start -= 1
    window = deque(list(samples)[start:])
    if not confirmation_window_ready(window, confirm_frames, confirm_span_s):
        return None
    points = {n: np.array([p[n] for _, p in window], dtype=float) for n in wanted}
    jitter = {n: float(np.ptp(path, axis=0).max()) for n, path in points.items()}
    if max(jitter.values()) <= max_jitter_px:
        return list(window), points, jitter

    # 若启用单帧离群点剔除（仅在样本数 >= max(confirm_frames + 2, 5) 时）：
    # 剔除偏离中位数最远的 1 帧后，若其余帧仍满足帧数、跨度与抖动阈值，则用内点中位数确认。
    # 连续锯齿抖动（如每帧 ±4 px 往复）剔除 1 帧后抖动仍不降，会被继续拒收。
    if allow_single_outlier and n_total >= max(confirm_frames + 2, 5):
        recent = deque(list(samples)[-max(confirm_frames + 2, 5):])
        if confirmation_window_ready(recent, confirm_frames + 1, confirm_span_s):
            recent_list = list(recent)
            all_pts = {n: np.array([p[n] for _, p in recent_list], dtype=float) for n in wanted}
            meds = {n: np.median(path, axis=0) for n, path in all_pts.items()}
            deviations = [
                max(float(np.abs(all_pts[n][i] - meds[n]).max()) for n in wanted)
                for i in range(len(recent_list))
            ]
            worst = int(np.argmax(deviations))
            inliers = deque(item for i, item in enumerate(recent_list) if i != worst)
            if confirmation_window_ready(inliers, confirm_frames, confirm_span_s):
                in_pts = {n: np.array([p[n] for _, p in inliers], dtype=float) for n in wanted}
                in_jitter = {n: float(np.ptp(path, axis=0).max()) for n, path in in_pts.items()}
                if max(in_jitter.values()) <= max_jitter_px:
                    return list(inliers), in_pts, in_jitter
    return None, points, jitter


class RingObserver:
    def __init__(self, source, size, *, confirm_frames=4, confirm_span_s=.25, poll_sleep=.04,
                 max_jitter_px=2.0, clock=time.monotonic, sleep=time.sleep):
        self.source, self.size, self.clock, self.sleep = source, size, clock, sleep
        self.confirm_frames = int(confirm_frames)
        self.confirm_span_s = float(confirm_span_s)
        self.poll_sleep = float(poll_sleep)
        self.max_jitter_px = float(max_jitter_px)
        self.identity = None
        self.sequence = -1
        self.acquired_at = float('-inf')
        self.span_s = None
        self.confirmation_frames = 0
        self.jitter_px = {}
        self.used_layout_fallback = False

    def observe(self, wanted, *, all_rings=False, floor, health=lambda: None, timeout=25,
                calibration_anchors=None, layout_fallback_after_s=None):
        samples = deque()
        two_ring_samples = deque()
        started = self.clock()
        deadline = started+timeout
        next_health = started
        last_state, jitter = [], None
        last_diag = {}
        self.used_layout_fallback = False
        used_fallback = False
        consecutive_misses = 0
        while self.clock() < deadline:
            if self.clock() >= next_health:
                try:
                    health()
                except Exception as exc:
                    raise type(exc)(f'{exc}（等待环 {sorted(wanted)}，末帧={last_state}，状态={last_diag}）') from exc
                next_health = self.clock()+.4
            state = self.source()
            capture = state['capture']
            meta = state['ring_observation']
            if capture['valid']:
                identity = state['session_id'], capture['epoch']
                size = [state['preview']['source_width'], state['preview']['source_height']]
                if size != self.size or self.identity not in (None, identity):
                    raise RuntimeError('放置测试的相机分辨率或采集会话发生变化')
                self.identity = identity
            seq, stamp = meta.get('source_sequence'), meta.get('acquired_monotonic_s')
            last_diag = dict(cap=bool(capture['valid']), ring=bool(meta['valid']),
                             seq=seq, age=None if stamp is None else round(self.clock() - stamp, 3),
                             n=len(samples))
            if (not capture['valid'] or not meta['valid']
                    or meta['capture_epoch'] != capture['epoch']
                    or stamp is None or not 0 <= self.clock()-stamp < .8):
                samples.clear()
                two_ring_samples.clear()
                used_fallback = False
                consecutive_misses = 0
            elif stamp > floor and seq is not None and seq > self.sequence:
                self.sequence = seq
                rings = state['rings']
                last_state = [(r['position_id'], round(r['digit_score'], 3),
                               round(r['center_x'], 2), round(r['center_y'], 2)) for r in rings]
                ids = [r['position_id'] for r in rings if r['position_id'] is not None]
                if all_rings:
                    # 允许画面边缘（如底部线束）多出未识别数字的小杂波圆，只要 3 个真环数字唯一且齐全即可。
                    unique = (len(ids) == len(set(ids)) == 3 and set(ids) == {1, 2, 3})
                else:
                    unique = all(ids.count(n) == 1 for n in wanted)
                centers = {r['position_id']: [r['center_x'], r['center_y']] for r in rings
                           if r['point_kind'] == 'ring_circle_center'}
                if calibration_anchors is not None:
                    centers = match_calibration_rings(rings, calibration_anchors)
                    unique = bool(centers)
                matched = (unique and wanted <= set(centers)
                           and all(np.isfinite(centers[n]).all() for n in wanted))
                frame_fallback = False
                is_two_ring = False
                elapsed_s = self.clock() - started
                if (not matched and calibration_anchors is None
                        and layout_fallback_after_s is not None
                        and elapsed_s >= float(layout_fallback_after_s)):
                    inferred = _infer_three_ring_layout(rings, size=self.size)
                    if inferred and wanted <= set(inferred):
                        centers = inferred
                        matched = True
                        frame_fallback = True
                    elif elapsed_s >= max(float(layout_fallback_after_s) + 1.5, 2.5):
                        inferred = _infer_two_ring_layout(rings, size=self.size)
                        if inferred and wanted <= set(inferred):
                            centers = inferred
                            matched = True
                            frame_fallback = True
                            is_two_ring = True
                if matched:
                    consecutive_misses = 0
                    # 三环实测与双环线性外推存在固定透视偏置（~8~10 px），严格分队列避免混算制造伪抖动。
                    buf = two_ring_samples if is_two_ring else samples
                    if buf and (stamp <= buf[-1][0] or stamp - buf[-1][0] > .8):
                        buf.clear()
                        if not is_two_ring:
                            used_fallback = False
                    if not is_two_ring:
                        used_fallback = used_fallback or frame_fallback
                    buf.append((stamp, {n: centers[n] for n in wanted}))
                    while buf and stamp - buf[0][0] > 2.5:
                        buf.popleft()
                    allow_outlier = (calibration_anchors is None and elapsed_s >= 1.5)
                    res = _trailing_stable_window(
                        buf, wanted, self.confirm_frames, self.confirm_span_s, self.max_jitter_px,
                        allow_single_outlier=allow_outlier,
                    )
                    if res is not None:
                        win, points, jitter = res
                        if win is not None:
                            self.acquired_at = stamp
                            self.confirmation_frames = len(win)
                            self.span_s = win[-1][0] - win[0][0]
                            self.jitter_px = jitter
                            self.used_layout_fallback = True if is_two_ring else used_fallback
                            return {n: np.median(path, axis=0) for n, path in points.items()}
                else:
                    # 偶发单帧漏检不立即清零（只要与上一有效帧间隔 <= 0.8s），连续 2 帧无效再清空。
                    consecutive_misses += 1
                    if consecutive_misses >= 2:
                        samples.clear()
                        two_ring_samples.clear()
                        used_fallback = False
            self.sleep(self.poll_sleep)
        raise RingObservationTimeout(f'没有连续读到稳定环心 {sorted(wanted)}，'
                                     f'末帧数字/分数/坐标 {last_state}，最近确认抖动 {jitter}')


def match_calibration_rings(rings, anchors):
    """Carry verified IDs across a bounded motion. Never infer IDs from layout."""
    rings = [r for r in rings if r['point_kind'] == 'ring_circle_center']
    if len(rings) < 3:
        return {}
    ids = sorted(anchors)
    previous = np.asarray([anchors[n] for n in ids])
    points = np.asarray([[r['center_x'], r['center_y']] for r in rings])
    if not np.isfinite(points).all():
        return {}
    spacing = np.linalg.norm(previous[:, None]-previous, axis=2)
    gate = min(140, .43*spacing[np.triu_indices(3, k=1)].min())
    distances = np.linalg.norm(previous[:, None]-points, axis=2)
    within = distances <= gate
    if not np.all(within.sum(axis=1) == 1):
        return {}
    matches = within.argmax(axis=1)
    for i, j in enumerate(matches):
        if rings[j]['position_id'] not in (None, ids[i]):
            return {}
    matched = set(matches)
    if any(r['position_id'] in anchors for j, r in enumerate(rings) if j not in matched):
        return {}
    return {n: points[j] for n, j in zip(ids, matches)}


def _filter_real_ring_candidates(rings, size=None):
    """过滤非环心、画面外无编号伪弧及明显偏小的杂波候选（如画面底部电线误检 r≈30~68px，真圆环 r≈85~115px）。"""
    w = None if size is None else float(size[0])
    h = None if size is None else float(size[1])
    out = []
    for r in rings:
        if r.get('point_kind') != 'ring_circle_center':
            continue
        radius = r.get('radius')
        if radius is not None and float(radius) < 50.0:
            continue
        cx, cy = r.get('center_x'), r.get('center_y')
        if cx is None or cy is None or not (np.isfinite(cx) and np.isfinite(cy)):
            continue
        # 无编号的画面外伪弧（例如底部线束拟合到 y=755 > 720）直接剔除
        if r.get('position_id') is None and w is not None and h is not None:
            if not (0.0 <= float(cx) < w and 0.0 <= float(cy) < h):
                continue
        out.append(r)
    return out


def _score_three_ring_triplet(triplet):
    """校验 3 个候选环是否满足共线、等距且已知编号无冲突；通过则返回 (排序分, {1:p1, 2:p2, 3:p3})。"""
    pts = np.asarray([[r['center_x'], r['center_y']] for r in triplet], dtype=float)
    order = np.argsort(pts[:, 0])
    ordered_rings = [triplet[int(i)] for i in order]
    p1, p2, p3 = pts[order[0]], pts[order[1]], pts[order[2]]
    d12 = float(np.linalg.norm(p2 - p1))
    d23 = float(np.linalg.norm(p3 - p2))
    d13 = float(np.linalg.norm(p3 - p1))
    if not (240.0 <= d12 <= 520.0 and 240.0 <= d23 <= 520.0 and d13 > 1e-6):
        return None
    ratio = d12 / d23
    if not (0.75 <= ratio <= 1.33):
        return None
    collinear_err = abs((p3[0] - p1[0]) * (p2[1] - p1[1]) - (p3[1] - p1[1]) * (p2[0] - p1[0])) / d13
    if collinear_err > 45.0:
        return None
    matched_ids = 0
    for slot, ring in zip((1, 2, 3), ordered_rings):
        pid = ring.get('position_id')
        if pid is not None:
            if int(pid) != slot:
                return None
            matched_ids += 1
    # 优先选匹配数字编号多、共线残差小、左右间距更对称的三元组
    score = (-matched_ids, collinear_err + abs(1.0 - ratio) * 100.0)
    return score, {1: p1.tolist(), 2: p2.tolist(), 3: p3.tolist()}


def _infer_three_ring_layout(rings, size=None):
    """数字受阴影遮挡或画面底部出现线束杂波时的兜底：在有效环候选中挑出共线等距且编号无冲突的 1/2/3 三元组。"""
    from itertools import combinations

    valid = _filter_real_ring_candidates(rings, size=size)
    if len(valid) < 3:
        return {}
    best = None
    for triplet in combinations(valid, 3):
        res = _score_three_ring_triplet(triplet)
        if res is None:
            continue
        if best is None or res[0] < best[0]:
            best = res
    return {} if best is None else best[1]


def _infer_two_ring_layout(rings, size=None):
    """单环被反光/遮挡漏检时的二级兜底：若稳定识别出 2 个不同编号真环且间距合法，按共线等距补全缺失的第 3 环。"""
    valid = _filter_real_ring_candidates(rings, size=size)
    by_id = {}
    for r in valid:
        pid = r.get('position_id')
        if pid in (1, 2, 3):
            pid = int(pid)
            if pid in by_id:
                return {}
            by_id[pid] = np.array([float(r['center_x']), float(r['center_y'])], dtype=float)
    if len(by_id) != 2:
        return {}
    ids = tuple(sorted(by_id))
    p_a, p_b = by_id[ids[0]], by_id[ids[1]]
    dist = float(np.linalg.norm(p_b - p_a))
    if ids == (1, 2):
        if not (240.0 <= dist <= 520.0) or p_b[0] <= p_a[0]:
            return {}
        p3 = 2.0 * p_b - p_a
        return {1: p_a.tolist(), 2: p_b.tolist(), 3: p3.tolist()}
    if ids == (2, 3):
        if not (240.0 <= dist <= 520.0) or p_b[0] <= p_a[0]:
            return {}
        p1 = 2.0 * p_a - p_b
        return {1: p1.tolist(), 2: p_a.tolist(), 3: p_b.tolist()}
    if ids == (1, 3):
        if not (480.0 <= dist <= 1040.0) or p_b[0] <= p_a[0]:
            return {}
        p2 = 0.5 * (p_a + p_b)
        return {1: p_a.tolist(), 2: p2.tolist(), 3: p_b.tolist()}
    return {}


def tick_after(value, previous):
    return 0 < (value-previous) % (1 << 32) < (1 << 31)


class RingTrial(ArmTrial):
    def __init__(self, client, output, calibration, observer, *, lower, simulate_grip=False,
                 reuse_ready_origin=False, assume_origin=False, real_tray=False, place_z_cdeg=DEFAULT_PLACE_Z_CDEG,
                 reload_z_cdeg=None, reload_after_place=True, align_tolerance_mm=None,
                 max_corrections=6, radial_offset_mm=0., tangent_offset_mm=0.,
                 yaw_offset_deg=0., ring_spacing_mm=0., survey_before_place=True,
                 survey_tolerance_mm=1.5, reobserve_between_places=True,
                 batch_observe_all=False, layout_fallback_after_s=0.6,
                 origin_model=None, save_snapshot=None, **timing):
        super().__init__(client, output, TrialTuning(tolerance_px=2), **timing)
        self.calibration, self.observer, self.lower = calibration, observer, lower
        self.simulate_grip = simulate_grip
        self.reuse_ready_origin = reuse_ready_origin
        self.assume_origin = bool(assume_origin)
        self.real_tray = bool(real_tray)
        self.place_z_cdeg = int(place_z_cdeg)
        self.reload_z_cdeg = int(place_z_cdeg if reload_z_cdeg is None else reload_z_cdeg)
        self.reload_after_place = bool(reload_after_place)
        self.align_tolerance_mm = None if align_tolerance_mm is None else float(align_tolerance_mm)
        self.max_corrections = int(max_corrections)
        self.radial_offset_mm = float(radial_offset_mm)
        self.tangent_offset_mm = float(tangent_offset_mm)
        self.yaw_offset_deg = float(yaw_offset_deg)
        self.ring_spacing_mm = float(ring_spacing_mm)
        self.survey_before_place = bool(survey_before_place)
        self.survey_tolerance_mm = float(survey_tolerance_mm)
        self.reobserve_between_places = bool(reobserve_between_places)
        self.batch_observe_all = bool(batch_observe_all)
        self.layout_fallback_after_s = float(layout_fallback_after_s)
        self.origin_model = origin_model
        self.save_snapshot = save_snapshot
        self.follow_controller = bool(self.real_tray or self.align_tolerance_mm is not None)
        if self.real_tray:
            validate_tray_z_cdeg('--place-z-cdeg', self.place_z_cdeg)
            validate_tray_z_cdeg('--reload-z-cdeg', self.reload_z_cdeg)

    def envelope(self, a):
        if self.follow_controller:
            return
        if (not -100.4 <= a['z_cdeg']/900 <= .2
                or not -max(self.calibration.max_reach, 60)-.6
                       <= a['reach_cdeg']*REACH_MM_PER_CDEG <= .4
                or abs(a['yaw_cdeg']/300) > self.calibration.max_yaw+.3):
            raise RuntimeError('云台反馈超出本次测试行程')

    def motion_feedback_level(self, arm, *, lower_z_cdeg=None, photo_return=False):
        if self.follow_controller:
            return FeedbackLevel.OK
        return super().motion_feedback_level(arm, lower_z_cdeg=lower_z_cdeg, photo_return=photo_return)

    def arrival_feedback_level(self, arm, target):
        if self.follow_controller:
            return FeedbackLevel.OK
        return super().arrival_feedback_level(arm, target)

    def vertical_feedback_level(self, arm, before, target_z):
        if self.follow_controller:
            return FeedbackLevel.OK
        return super().vertical_feedback_level(arm, before, target_z)

    def wait_key(self, timeout=600):
        self.record('waiting_for_controller')
        deadline = self.clock()+timeout
        last_tick = None
        saw_origin_start = False
        while self.clock() < deadline:
            generation = self.client.arm_generation
            try:
                arm = self.client.arm_status()
            except OSError:
                last_tick, saw_origin_start = None, False
                self.sleep(.15)
                continue
            if not arm['standalone_test_mode']:
                raise RuntimeError('当前电控是整车固件，需切换到独立云台测试固件')
            tick = arm['tick']
            if last_tick is None or (tick != last_tick and not tick_after(tick, last_tick)):
                # A new link or restarted controller may already report an old READY.
                saw_origin_start = (arm['state_name'] == 'NEED_ORIGIN'
                                    and not arm['origins_valid'] and self._free_origin_context(arm))
                self.record('press_key', message='请把云台摆到标定对应原点，再短按并松开 KEY0 或 KEY1')
            elif tick_after(tick, last_tick):
                count = self.client.arm_generation - generation
                for report in list(self.client.arm_events)[-count:] if count else ():
                    if (not tick_after(report['tick'], last_tick)
                            or tick_after(report['tick'], tick)):
                        continue
                    state = report['state_name']
                    if not self._free_origin_context(report) or state not in ('NEED_ORIGIN', 'ZEROING', 'READY'):
                        saw_origin_start = False
                    elif state in ('NEED_ORIGIN', 'ZEROING'):
                        saw_origin_start = state == 'ZEROING' or not report['origins_valid']
                if (saw_origin_start and arm['state_name'] == 'READY' and arm['origins_valid']
                        and not arm['fault'] and arm['command_id'] == 0 and arm['opcode'] == 1
                        and self._free_origin_context(arm)):
                    self.origin_health()
                    self.record('key_origin_confirmed', arm=arm)
                    return
            last_tick = tick
            self.sleep(.08)
        raise TimeoutError('未收到新 KEY 对应的记录原点动作')

    def confirm_origin_software(self, timeout=8.0):
        """操作者显式选择免按键启动：默认当前云台已在原点，必要时自动退出残留测试态并下发 arm_zero(1) 确认原点。"""
        arm = self.client.arm_status()
        if not arm['standalone_test_mode']:
            raise RuntimeError('当前电控是整车固件，需切换到独立云台测试固件')
        if arm['state_name'] in ('READY', 'READY_LEAVE') and arm['origins_valid'] and not arm['fault']:
            self.record('software_origin_reused', state=arm['state_name'],
                        pose_cdeg=[arm['z_cdeg'], arm['yaw_cdeg'], arm['reach_cdeg']])
            return arm
        if arm['state_name'] in ('WAIT_VISION', 'ALIGNED', 'PLACED', 'PICKED') and not arm['fault'] and abs(arm['z_cdeg']) <= 450:
            self.record('software_origin_stopping_stale', state=arm['state_name'],
                        pose_cdeg=[arm['z_cdeg'], arm['yaw_cdeg'], arm['reach_cdeg']])
            self.client.stop(0)
            self.sleep(.15)
            arm = self.client.arm_status()
        zero_cmd_id = max(1, int(self.clock() * 10) & 0x7fffffff)
        if zero_cmd_id == arm.get('command_id'):
            zero_cmd_id += 1
        self.record('software_origin_zeroing', state=arm['state_name'], origins_valid=arm['origins_valid'],
                    command_id=zero_cmd_id)
        self.client.arm_zero(zero_cmd_id)
        deadline = self.clock() + timeout
        while self.clock() < deadline:
            arm = self.client.arm_status()
            if arm['fault']:
                raise RuntimeError(f'软件记录原点失败，电控故障 fault={arm["fault"]}')
            if arm['state_name'] == 'READY' and arm['origins_valid']:
                self.record('software_origin_confirmed', arm=arm)
                return arm
            self.sleep(.08)
        raise TimeoutError(f'软件记录原点超时 (state={arm["state_name"]}, origins_valid={arm["origins_valid"]})')

    @staticmethod
    def _free_origin_context(arm):
        return arm['standalone_test_mode'] and not any(arm[k] for k in ('route_id', 'point_index', 'work_id'))

    def origin_health(self):
        arm = self.client.arm_status()
        self.envelope(arm)
        cmd_ok = (arm['command_id'] >= 0) if self.assume_origin else (arm['command_id'] == 0)
        if (arm['state_name'] != 'READY' or not arm['origins_valid']
                or not arm['standalone_test_mode'] or arm['fault'] or not cmd_ok
                or any(abs(arm[k]) > 50 for k in ('z_cdeg', 'yaw_cdeg', 'reach_cdeg'))):
            raise RuntimeError('新原点未就绪或云台已离开原点')
        chassis = self.client.status()
        if chassis['state_name'] != 'EMPTY' or chassis['fault'] or chassis['chassis_fault']:
            raise RuntimeError('底盘未处于无故障 EMPTY 状态')
        return arm

    def real_tray_origin_health(self):
        arm = self.client.arm_status()
        if not arm['standalone_test_mode']:
            raise RuntimeError('当前电控不是独立云台测试固件')
        if not arm.get('tray_enabled'):
            raise RuntimeError('电控固件未启用托盘功能，无法执行 --real-tray 放置与回抓')
        if arm.get('tray_uncertain'):
            raise RuntimeError('电控报告托盘状态不确定，请检查清理后再运行')
        if arm['state_name'] not in ('READY', 'READY_LEAVE') or not arm['origins_valid'] or arm['fault']:
            raise RuntimeError(f'云台未处于可切入状态 (state={arm["state_name"]}, origins_valid={arm["origins_valid"]}, fault={arm["fault"]})')
        if abs(arm['z_cdeg']) > 450:
            raise RuntimeError(f'云台未处于拍照高度 z=0，当前 z_cdeg={arm["z_cdeg"]}')
        chassis = self.client.status()
        if chassis['state_name'] != 'EMPTY' or chassis['fault'] or chassis['chassis_fault']:
            raise RuntimeError('底盘未处于无故障 EMPTY 状态')
        return arm

    def observation_health(self):
        arm = self.checked_arm()
        self.envelope(arm)
        if arm['state_name'] not in ('WAIT_VISION', 'ALIGNED') or abs(arm['z_cdeg']) > 135:
            raise RuntimeError('云台未停在标定拍照高度')
        return arm

    def place_to_ring(self, position, target_horizontal, expected_tray_count):
        place_pose = [self.place_z_cdeg, target_horizontal[1], target_horizontal[2]]
        self.command += 1
        self.record('tray_place_request', position=position, command=self.command,
                    target_cdeg=place_pose, expected_tray_count=expected_tray_count)
        self.client.arm_tray_place(*self.context, self.command, position,
                                   *(v / 100 for v in place_pose))
        placed = self.wait_arm('PLACED', ('TRAY_UNLOADING',), timeout=90)
        if placed.get('tray_count') != expected_tray_count - 1:
            raise RuntimeError(f'放置后托盘计数异常：期望 {expected_tray_count - 1}，实际 {placed.get("tray_count")}')
        self.record('tray_place_completed', position=position, target_cdeg=place_pose,
                    tray_count=placed['tray_count'], arm=placed)
        return placed

    def reload_from_ring(self, position, target_horizontal, expected_tray_count):
        self.record('tray_reload_align_request', position=position, target_cdeg=target_horizontal)
        aligned = self.align_to(target_horizontal)
        aligned_id = aligned['aligned_command_id']
        self.command += 1
        self.record('tray_reload_pick_request', position=position, command=self.command,
                    reference_id=aligned_id, reload_z_cdeg=self.reload_z_cdeg)
        self.client.arm_tray_reload_pick(*self.context, self.command, position,
                                         self.reload_z_cdeg / 100, aligned_id)
        lower = self.wait_arm('WAIT_GRIP', ('LOWERING',), vertical_from=aligned, timeout=40)
        self.command += 1
        self.record('tray_reload_grip_done_request', position=position, command=self.command,
                    reference_id=aligned_id, expected_tray_count=expected_tray_count + 1)
        self.client.arm_grip_done(*self.context, self.command, aligned_id)
        picked = self.wait_arm('PICKED', ('LIFTING', 'TRAY_LOADING'), timeout=90)
        if picked.get('tray_count') != expected_tray_count + 1:
            raise RuntimeError(f'回抓后托盘计数异常：期望 {expected_tray_count + 1}，实际 {picked.get("tray_count")}')
        self.record('tray_reload_completed', position=position, reload_z_cdeg=self.reload_z_cdeg,
                    lower_z_cdeg=lower['z_cdeg'], tray_count=picked['tray_count'], arm=picked)
        return picked

    def survey_rings_closed_loop(self, order, coarse_targets, test_id):
        """在满盘 3 块状态下借 work_id=102 飞到每个环正上方做与 ba99440 一致的近景闭环精对准，再回 READY_LEAVE 进入放置。"""
        self.context = test_id, 0, 102
        self.command = 1
        self.started = True
        self.record('survey_started', order=order, test_id=test_id,
                    tolerance_mm=self.survey_tolerance_mm)
        self.client.arm_test_begin(test_id, 102)
        self.wait_arm('WAIT_VISION', ('PREPARING',), timeout=20)
        verified = {}
        trim = np.array([self.radial_offset_mm, self.tangent_offset_mm], dtype=float)
        yaw_trim_cdeg = round(self.yaw_offset_deg * 300)
        for position in order:
            target = list(coarse_targets[position])
            self.record('survey_approach_ring', position=position, target_cdeg=target)
            arm = self.align_to(target)
            final_offset = None
            for attempt in range(7):
                pts = self.observer.observe({position}, floor=self.clock() + .15,
                                            health=self.observation_health, timeout=12)
                arm = self.observation_health()
                pixel = pts[position]
                offset = self.calibration.offset(pixel, coarse=True, margin_mm=80.)
                final_offset = offset
                err_mm = float(np.linalg.norm(offset))
                self.record('survey_visual_check', position=position, attempt=attempt,
                            pixel=[round(float(v), 2) for v in pixel],
                            residual_mm=[round(float(v), 2) for v in offset],
                            residual_norm_mm=round(err_mm, 2),
                            arm_cdeg=[arm['z_cdeg'], arm['yaw_cdeg'], arm['reach_cdeg']])
                if err_mm <= self.survey_tolerance_mm or attempt == 6:
                    break
                # 严格沿用 ba99440 的小步微调（<=3 mm、<=0.9°），触发电控直动微调不回缩避让。
                limited = offset * min(1., 3. / err_mm)
                delta_world = self.calibration.world_point([arm['yaw_cdeg'], arm['reach_cdeg']], limited)
                correction = self.calibration.target(delta_world, local_correction=True,
                                                     follow_controller=self.follow_controller)
                if abs(correction[1] - arm['yaw_cdeg']) > 270:
                    correction = [0, arm['yaw_cdeg'] + int(math.copysign(270, correction[1] - arm['yaw_cdeg'])),
                                  correction[2]]
                if correction == target:
                    break
                target = correction
                arm = self.align_to(target)
            if np.any(trim) or yaw_trim_cdeg:
                w = self.calibration.world_point([arm['yaw_cdeg'], arm['reach_cdeg']], trim)
                t = self.calibration.target(w, follow_controller=self.follow_controller)
                verified[position] = [0, t[1] + yaw_trim_cdeg, t[2]]
            else:
                verified[position] = [0, arm['yaw_cdeg'], arm['reach_cdeg']]
            self.record('survey_ring_verified', position=position,
                        verified_target_cdeg=verified[position],
                        final_residual_mm=None if final_offset is None else [round(float(v), 2) for v in final_offset])
            self.survey_residuals[position] = (
                None if final_offset is None else [float(final_offset[0]), float(final_offset[1])]
            )
        self.command += 1
        self.client.arm_finish(*self.context, self.command)
        self.wait_arm('READY_LEAVE', ('PARKING',), timeout=40)
        self.record('survey_completed', verified_targets_cdeg=verified)
        return verified

    def save_coordinates_csv(self, order, points, init_targets, final_targets, *,
                             use_survey, placed_items=None, append_history=False):
        fieldnames = [
            'timestamp', 'run_dir', 'order', 'mode', 'position',
            'init_pixel_x', 'init_pixel_y',
            'init_yaw_cdeg', 'init_reach_cdeg', 'init_yaw_deg', 'init_reach_mm',
            'final_yaw_cdeg', 'final_reach_cdeg', 'final_yaw_deg', 'final_reach_mm',
            'residual_radial_mm', 'residual_tangent_mm', 'residual_norm_mm',
            'place_z_cdeg', 'reload_z_cdeg', 'reobserved_before_place',
            'placed_ok', 'reloaded_ok',
        ]
        stamp = time.strftime('%Y-%m-%d %H:%M:%S', time.localtime())
        order_str = ''.join(str(n) for n in order)
        mode = ('origin_model' if self.origin_model is not None else
                ('closed_loop_survey' if use_survey else 'open_loop'))
        placed_items = placed_items or {}
        rows = []
        for pos in order:
            px = points[pos]
            it = init_targets[pos]
            ft = final_targets[pos]
            res = self.survey_residuals.get(pos)
            item = placed_items.get(pos, {})
            rows.append(dict(
                timestamp=stamp,
                run_dir=self.output.name,
                order=order_str,
                mode=mode,
                position=pos,
                init_pixel_x=round(float(px[0]), 2),
                init_pixel_y=round(float(px[1]), 2),
                init_yaw_cdeg=int(it[1]),
                init_reach_cdeg=int(it[2]),
                init_yaw_deg=round(it[1] / 300, 3),
                init_reach_mm=round(it[2] * REACH_MM_PER_CDEG, 2),
                final_yaw_cdeg=int(ft[1]),
                final_reach_cdeg=int(ft[2]),
                final_yaw_deg=round(ft[1] / 300, 3),
                final_reach_mm=round(ft[2] * REACH_MM_PER_CDEG, 2),
                residual_radial_mm='' if res is None else round(res[0], 2),
                residual_tangent_mm='' if res is None else round(res[1], 2),
                residual_norm_mm='' if res is None else round(float(np.linalg.norm(res)), 2),
                place_z_cdeg=self.place_z_cdeg,
                reload_z_cdeg=self.reload_z_cdeg,
                reobserved_before_place=bool(item.get('reobserved_before_place', False)),
                placed_ok=bool(item.get('physical_place_completed', False)),
                reloaded_ok=bool(item.get('reloaded', False)),
            ))
        run_csv = self.output / 'ring_coordinates.csv'
        with run_csv.open('w', newline='', encoding='utf-8') as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(rows)
        history_csv = self.output.parent / 'ring_coordinates_history.csv'
        if append_history:
            write_header = not history_csv.exists() or history_csv.stat().st_size == 0
            with history_csv.open('a', newline='', encoding='utf-8') as f:
                writer = csv.DictWriter(f, fieldnames=fieldnames)
                if write_header:
                    writer.writeheader()
                writer.writerows(rows)
        self.record('coordinates_csv_saved', run_csv=str(run_csv),
                    history_csv=str(history_csv) if append_history else None,
                    rows=len(rows))
        return run_csv, history_csv

    def reobserve_next_ring(self, position, prev_world, prev_target, *,
                            auto_scale=1.0, trim=None, yaw_trim_cdeg=0):
        """每次放完回到 PLACED 后，按当前真实云台编码器重拍下一个目标环并重算坐标；超时或跳变自动兜底。"""
        trim = np.zeros(2, dtype=float) if trim is None else trim

        def placed_health():
            arm = self.checked_arm()
            if arm['state_name'] != 'PLACED' or arm['fault'] or abs(arm['z_cdeg']) > 2500:
                raise RuntimeError(f'放置后未停稳在可拍照状态 (state={arm["state_name"]}, z_cdeg={arm["z_cdeg"]})')
            return arm

        try:
            pts = self.observer.observe({position}, all_rings=False, floor=self.clock() + .15,
                                        health=placed_health, timeout=2.5)
            arm = placed_health()
            offset = self.calibration.offset(pts[position], coarse=True, margin_mm=80.)
            new_world = self.calibration.world_point(
                [arm['yaw_cdeg'], arm['reach_cdeg']], offset * auto_scale + trim)
            drift_mm = float(np.linalg.norm(new_world - prev_world))
            if drift_mm > 35.0:
                self.record('ring_reobserve_rejected', position=position,
                            drift_mm=round(drift_mm, 2),
                            placed_pose_cdeg=[arm['z_cdeg'], arm['yaw_cdeg'], arm['reach_cdeg']],
                            pixel=[round(float(v), 2) for v in pts[position]])
                return prev_world, prev_target, False
            t = self.calibration.target(new_world, follow_controller=self.follow_controller)
            new_target = [t[0], t[1] + yaw_trim_cdeg, t[2]]
            self.record('ring_reobserved_at_placed', position=position,
                        placed_pose_cdeg=[arm['z_cdeg'], arm['yaw_cdeg'], arm['reach_cdeg']],
                        pixel=[round(float(v), 2) for v in pts[position]],
                        old_target_cdeg=prev_target, new_target_cdeg=new_target,
                        new_target_human=dict(yaw_deg=round(new_target[1] / 300, 2),
                                              reach_mm=round(new_target[2] * REACH_MM_PER_CDEG, 2)),
                        drift_mm=round(drift_mm, 2))
            return new_world, new_target, True
        except (TimeoutError, ValueError) as exc:
            self.record('ring_reobserve_fallback', position=position, reason=str(exc),
                        fallback_target_cdeg=prev_target)
            return prev_world, prev_target, False

    def _run_real_tray_origin_model(self, order, test_id, start_arm):
        """逐环按任务顺序在当前原点/拍照位只识别目标环、用原点运动学模型实时算坐标并放置。"""
        work_id = 103 if self.reload_after_place else 104
        points = {}
        world = {}
        targets = {}
        init_targets = {}
        placed_items = {}

        def predict_for_ring(position, arm_state, pixel):
            horiz = [arm_state['yaw_cdeg'], arm_state['reach_cdeg']]
            w = self.origin_model.predict_world(pixel, horizontal_cdeg=horiz)
            t = self.origin_model.predict_target(
                pixel,
                horizontal_cdeg=horiz,
                calibration=self.calibration,
                follow_controller=self.follow_controller,
                radial_offset_mm=self.radial_offset_mm,
                tangent_offset_mm=self.tangent_offset_mm,
                yaw_offset_deg=self.yaw_offset_deg,
            )
            human = dict(yaw_deg=round(t[1] / 300, 2), reach_mm=round(t[2] * REACH_MM_PER_CDEG, 2))
            self.record('origin_ring_confirmed', position=position, work_id=work_id,
                        pose_cdeg=[arm_state['z_cdeg'], arm_state['yaw_cdeg'], arm_state['reach_cdeg']],
                        center_px=[round(float(v), 2) for v in pixel],
                        world_mm=[round(float(v), 2) for v in w],
                        target_cdeg=t, target_human=human,
                        origin_model_type=self.origin_model.model_type,
                        origin_model_r0_mm=round(self.origin_model.r0_mm, 3),
                        origin_model_y_lat_mm=round(self.origin_model.y_lat_mm, 3),
                        place_z_cdeg=self.place_z_cdeg, reload_z_cdeg=self.reload_z_cdeg,
                        confirmation_frames=self.observer.confirmation_frames,
                        jitter_px=self.observer.jitter_px)
            return w, t, human

        def placed_photo_health():
            arm = self.checked_arm()
            if arm['state_name'] != 'PLACED' or arm['fault'] or abs(arm['z_cdeg']) > 450:
                raise RuntimeError(f'放置后未停稳在可拍照高度 (state={arm["state_name"]}, z_cdeg={arm["z_cdeg"]})')
            return arm

        first_pos = order[0]
        obs_first = self.observer.observe({first_pos}, all_rings=False, floor=self.clock(),
                                          health=self.real_tray_origin_health,
                                          layout_fallback_after_s=self.layout_fallback_after_s)
        start_arm = self.real_tray_origin_health()
        if self.clock() - self.observer.acquired_at >= .8:
            raise RuntimeError(f'圆环 {first_pos} 初始观测已过期')
        points[first_pos] = obs_first[first_pos]
        world[first_pos], targets[first_pos], first_human = predict_for_ring(
            first_pos, start_arm, points[first_pos])
        init_targets[first_pos] = list(targets[first_pos])
        if self.save_snapshot is not None:
            try:
                self.save_snapshot(self.output / f'ring_{first_pos}_detected.jpg',
                                   {first_pos: points[first_pos]}, {first_pos: first_human})
            except Exception as snap_exc:
                self.record('snapshot_failed', reason=str(snap_exc))

        self.context = test_id, 0, work_id
        self.command = 1
        self.started = True
        self.client.arm_test_begin(test_id, work_id)
        ready_arm = self.wait_arm('WAIT_VISION', ('PREPARING',), timeout=20)
        if ready_arm.get('tray_count') != 3:
            raise RuntimeError(f'arm_test_begin 后电控托盘计数异常：期望 3，实际 {ready_arm.get("tray_count")}')
        tray_count = ready_arm['tray_count']
        try:
            for idx, position in enumerate(order):
                if idx > 0:
                    obs = self.observer.observe({position}, all_rings=False, floor=self.clock() + .15,
                                                health=placed_photo_health, timeout=15,
                                                layout_fallback_after_s=self.layout_fallback_after_s)
                    arm = placed_photo_health()
                    if self.clock() - self.observer.acquired_at >= .8:
                        raise RuntimeError(f'圆环 {position} 放前观测已过期')
                    points[position] = obs[position]
                    world[position], targets[position], human = predict_for_ring(
                        position, arm, points[position])
                    init_targets[position] = list(targets[position])
                    if self.save_snapshot is not None:
                        try:
                            self.save_snapshot(self.output / f'ring_{position}_detected.jpg',
                                               {position: points[position]}, {position: human})
                        except Exception as snap_exc:
                            self.record('snapshot_failed', reason=str(snap_exc))
                placed = self.place_to_ring(position, targets[position], tray_count)
                tray_count = placed['tray_count']
                item = dict(position=position,
                            center_px=points[position].tolist(),
                            place_target_cdeg=[self.place_z_cdeg, targets[position][1], targets[position][2]],
                            placed_tray_count=tray_count,
                            reobserved_before_place=(idx > 0),
                            reloaded=False,
                            physical_place_completed=True)
                self.results.append(item)
                placed_items[position] = item
            if self.reload_after_place:
                for position in order:
                    picked = self.reload_from_ring(position, targets[position], tray_count)
                    tray_count = picked['tray_count']
                    placed_items[position].update(
                        reloaded=True,
                        reload_z_cdeg=self.reload_z_cdeg,
                        reload_tray_count=tray_count,
                    )
        finally:
            completed_order = [p for p in order if p in points]
            if completed_order:
                self.save_coordinates_csv(completed_order, points, init_targets, targets,
                                          use_survey=False, placed_items=placed_items,
                                          append_history=True)
        self.command += 1
        self.client.arm_finish(*self.context, self.command)
        final_arm = self.wait_arm('READY_LEAVE', ('PARKING',), timeout=40)
        expected_final_count = 3 if self.reload_after_place else 0
        if final_arm.get('tray_count') != expected_final_count:
            raise RuntimeError(f'结束时托盘计数异常：期望 {expected_final_count}，实际 {final_arm.get("tray_count")}')
        result = dict(mode='real_tray_processing' if self.reload_after_place else 'real_tray_storage',
                      work_id=work_id, order=order, positions=self.results,
                      origin_model_used=True, sequential_per_ring=True,
                      reloaded=self.reload_after_place, physical_place_completed=True,
                      coordinates_csv=str(self.output / 'ring_coordinates.csv'),
                      history_csv=str(self.output.parent / 'ring_coordinates_history.csv'),
                      final_arm=final_arm)
        self.record('ring_sequence_completed', **result)
        return result

    def run_real_tray(self, order, test_id):
        self.survey_residuals = {}
        initial = self.client.arm_status()
        if self.assume_origin:
            if initial['state_name'] not in ('READY', 'READY_LEAVE') or not initial['origins_valid']:
                self.confirm_origin_software()
        elif initial['state_name'] == 'NEED_ORIGIN' or not initial['origins_valid']:
            self.wait_key()
        start_arm = self.real_tray_origin_health()
        self.record('real_tray_ready', state=start_arm['state_name'],
                    tray_count=start_arm['tray_count'],
                    start_pose_cdeg=[start_arm['z_cdeg'], start_arm['yaw_cdeg'], start_arm['reach_cdeg']])
        if self.origin_model is not None:
            return self._run_real_tray_origin_model(order, test_id, start_arm)
        points = self.observer.observe({1, 2, 3}, all_rings=True, floor=self.clock(),
                                       health=self.real_tray_origin_health)
        start_arm = self.real_tray_origin_health()
        if self.clock() - self.observer.acquired_at >= .8:
            raise RuntimeError('圆环初始观测已过期')
        horizontal = [start_arm['yaw_cdeg'], start_arm['reach_cdeg']]
        raw_offsets = {n: self.calibration.offset(points[n], coarse=True, margin_mm=80.)
                       for n in (1, 2, 3)}
        raw_d12 = float(np.linalg.norm(raw_offsets[1] - raw_offsets[2]))
        raw_d23 = float(np.linalg.norm(raw_offsets[2] - raw_offsets[3]))
        raw_d13 = float(np.linalg.norm(raw_offsets[1] - raw_offsets[3]))
        raw_spacing_mm = {'1-2': round(raw_d12, 2), '2-3': round(raw_d23, 2), '1-3': round(raw_d13, 2)}
        auto_scale = 1.0
        use_origin_model = self.origin_model is not None
        if use_origin_model:
            if (abs(start_arm['z_cdeg']) > 135 or abs(horizontal[0]) > 180 or abs(horizontal[1]) > 180):
                raise RuntimeError(
                    f'原点预测模型要求在标定拍照原点采集 (当前姿态 {[start_arm["z_cdeg"], horizontal[0], horizontal[1]]})')
            use_survey = False
            use_reobserve = False
            trim = np.array([self.radial_offset_mm, self.tangent_offset_mm], dtype=float)
            yaw_trim_cdeg = round(self.yaw_offset_deg * 300)
            world = {n: self.origin_model.predict_world(points[n]) for n in (1, 2, 3)}
            targets = {
                n: self.origin_model.predict_target(
                    points[n],
                    calibration=self.calibration,
                    follow_controller=self.follow_controller,
                    radial_offset_mm=self.radial_offset_mm,
                    tangent_offset_mm=self.tangent_offset_mm,
                    yaw_offset_deg=self.yaw_offset_deg,
                )
                for n in order
            }
        else:
            if self.ring_spacing_mm > 0 and raw_d13 > 1e-3 and raw_d23 > 1e-3:
                ratio = raw_d12 / raw_d23
                candidate = (2.0 * self.ring_spacing_mm) / raw_d13
                if 0.9 <= ratio <= 1.1 and 0.75 <= candidate <= 1.35:
                    auto_scale = candidate
            use_survey = self.survey_before_place and start_arm.get('tray_count') == 3
            use_reobserve = self.reobserve_between_places and not use_survey
            trim = np.zeros(2, dtype=float) if use_survey else np.array([self.radial_offset_mm, self.tangent_offset_mm], dtype=float)
            world = {n: self.calibration.world_point(horizontal, raw_offsets[n] * auto_scale + trim)
                     for n in (1, 2, 3)}
            yaw_trim_cdeg = 0 if use_survey else round(self.yaw_offset_deg * 300)
            targets = {}
            for n in order:
                t = self.calibration.target(world[n], follow_controller=self.follow_controller)
                targets[n] = [t[0], t[1] + yaw_trim_cdeg, t[2]]
        init_targets = {n: list(targets[n]) for n in order}
        spacing_mm = {
            '1-2': round(float(np.linalg.norm(world[1] - world[2])), 2),
            '2-3': round(float(np.linalg.norm(world[2] - world[3])), 2),
            '1-3': round(float(np.linalg.norm(world[1] - world[3])), 2),
        }
        target_summary = {
            n: dict(yaw_deg=round(targets[n][1] / 300, 2),
                    reach_mm=round(targets[n][2] * REACH_MM_PER_CDEG, 2))
            for n in order
        }
        if self.save_snapshot is not None:
            try:
                self.save_snapshot(self.output / 'rings_detected.jpg', points, target_summary)
            except Exception as snap_exc:
                self.record('snapshot_failed', reason=str(snap_exc))
        work_id = 103 if self.reload_after_place else 104
        self.record('all_rings_confirmed', order=order, work_id=work_id,
                    start_horizontal_cdeg=horizontal,
                    centers={n: [round(float(v), 2) for v in p] for n, p in points.items()},
                    world_mm={n: [round(float(v), 2) for v in world[n]] for n in (1, 2, 3)},
                    raw_ring_spacing_mm=raw_spacing_mm,
                    auto_scale=round(auto_scale, 4),
                    ring_spacing_mm=spacing_mm,
                    approach_targets_cdeg=targets,
                    approach_targets_human=target_summary,
                    origin_model_used=use_origin_model,
                    origin_model_type=self.origin_model.model_type if use_origin_model else None,
                    origin_model_r0_mm=round(self.origin_model.r0_mm, 3) if use_origin_model else None,
                    origin_model_y_lat_mm=round(self.origin_model.y_lat_mm, 3) if use_origin_model else None,
                    closed_loop_survey=use_survey,
                    reobserve_between_places=use_reobserve,
                    offset_trim=dict(radial_mm=self.radial_offset_mm,
                                     tangent_mm=self.tangent_offset_mm,
                                     yaw_deg=self.yaw_offset_deg),
                    place_z_cdeg=self.place_z_cdeg, reload_z_cdeg=self.reload_z_cdeg,
                    reload_after_place=self.reload_after_place,
                    confirmation_frames=self.observer.confirmation_frames,
                    jitter_px=self.observer.jitter_px)
        place_test_id = test_id
        if use_survey:
            targets = self.survey_rings_closed_loop(order, targets, test_id)
            place_test_id = test_id + 1
        # 先落盘一次单次 CSV，即使中途停止也能保留对准坐标。
        self.save_coordinates_csv(order, points, init_targets, targets,
                                  use_survey=use_survey, append_history=False)
        self.context = place_test_id, 0, work_id
        self.command = 1
        self.started = True
        self.client.arm_test_begin(place_test_id, work_id)
        ready_arm = self.wait_arm('WAIT_VISION', ('PREPARING',), timeout=20)
        if ready_arm.get('tray_count') != 3:
            raise RuntimeError(f'arm_test_begin 后电控托盘计数异常：期望 3，实际 {ready_arm.get("tray_count")}')
        tray_count = ready_arm['tray_count']
        placed_items = {}
        try:
            for idx, position in enumerate(order):
                reobserved = False
                if idx > 0 and use_reobserve:
                    world[position], targets[position], reobserved = self.reobserve_next_ring(
                        position, world[position], targets[position],
                        auto_scale=auto_scale, trim=trim, yaw_trim_cdeg=yaw_trim_cdeg)
                placed = self.place_to_ring(position, targets[position], tray_count)
                tray_count = placed['tray_count']
                item = dict(position=position,
                            center_px=points[position].tolist(),
                            place_target_cdeg=[self.place_z_cdeg, targets[position][1], targets[position][2]],
                            placed_tray_count=tray_count,
                            reobserved_before_place=reobserved,
                            reloaded=False,
                            physical_place_completed=True)
                self.results.append(item)
                placed_items[position] = item
            if self.reload_after_place:
                for position in order:
                    picked = self.reload_from_ring(position, targets[position], tray_count)
                    tray_count = picked['tray_count']
                    placed_items[position].update(
                        reloaded=True,
                        reload_z_cdeg=self.reload_z_cdeg,
                        reload_tray_count=tray_count,
                    )
        finally:
            self.save_coordinates_csv(order, points, init_targets, targets,
                                      use_survey=use_survey, placed_items=placed_items,
                                      append_history=True)
        self.command += 1
        self.client.arm_finish(*self.context, self.command)
        final_arm = self.wait_arm('READY_LEAVE', ('PARKING',), timeout=40)
        expected_final_count = 3 if self.reload_after_place else 0
        if final_arm.get('tray_count') != expected_final_count:
            raise RuntimeError(f'结束时托盘计数异常：期望 {expected_final_count}，实际 {final_arm.get("tray_count")}')
        result = dict(mode='real_tray_processing' if self.reload_after_place else 'real_tray_storage',
                      work_id=work_id, order=order, positions=self.results,
                      reloaded=self.reload_after_place, physical_place_completed=True,
                      coordinates_csv=str(self.output / 'ring_coordinates.csv'),
                      history_csv=str(self.output.parent / 'ring_coordinates_history.csv'),
                      final_arm=final_arm)
        self.record('ring_sequence_completed', **result)
        return result

    def cycle(self, position, expected_world, target, *, hold=False):
        self.record('approach_ring', position=position, target_cdeg=target)
        self.align_to(target)
        local_world = None
        tolerance_mm = self.calibration.limit_mm if self.align_tolerance_mm is None else self.align_tolerance_mm
        extrapolation_mm = 80. if self.align_tolerance_mm is not None else None
        attempts = max(1, self.max_corrections + 1)
        for attempt in range(attempts):
            points = self.observer.observe({position}, floor=self.clock()+.15,
                                           health=self.observation_health, timeout=15)
            arm = self.observation_health()
            if self.clock()-self.observer.acquired_at >= .8:
                raise RuntimeError('圆环中心观测已过期')
            pixel = points[position]
            offset = self.calibration.offset(pixel, coarse=extrapolation_mm is not None,
                                             margin_mm=extrapolation_mm)
            world = self.calibration.world_point([arm['yaw_cdeg'], arm['reach_cdeg']], offset)
            if local_world is None:
                # The first close view and origin view each carry calibration
                # error. Subsequent corrections only compare to the fixed
                # local anchor and still require a freshly recognized ID.
                distance = float(np.linalg.norm(world-expected_world))
                if distance > max(6, 3*tolerance_mm):
                    raise RuntimeError(f'新观测与原点识别的位置相差 {distance:.2f} mm')
                local_world = world
            else:
                distance = float(np.linalg.norm(world-local_world))
                if distance > 6:
                    raise RuntimeError(f'微调画面中的环心偏离首次近距离观测 {distance:.2f} mm')
            self.record('ring_visual_check', position=position, aligned_pixel=pixel.tolist(),
                        residual_mm=offset.tolist(), correction=attempt,
                        association_distance_mm=distance)
            if np.linalg.norm(offset) <= tolerance_mm:
                break
            if attempt == attempts - 1:
                raise RuntimeError(f'圆心对齐未达到 {tolerance_mm:g} mm 视觉容差')
            correction = self.ring_correction_target(arm, offset)
            if correction == target:
                raise RuntimeError('纠偏目标未变化，停止重复发送')
            target = correction
            self.align_to(target)
        lowered = lifted_z_cdeg = None
        if self.lower:
            self.record('ring_vertical_cycle', position=position, drop_mm=FIXED_DROP_MM,
                        simulated_action='grip' if self.simulate_grip else 'release')
            lower, lifted = self.lower_and_lift(arm, release=not self.simulate_grip)
            lowered = (arm['z_cdeg']-lower['z_cdeg'])/900
            lifted_z_cdeg = lifted['z_cdeg']
        if not hold and (target != ORIGIN or self.lower):
            self.align_to(ORIGIN)
        result = dict(position=position, aligned_pixel=pixel.tolist(), residual_mm=offset.tolist(),
                      lowered_mm=lowered, lifted_z_cdeg=lifted_z_cdeg,
                      returned_to_origin=not hold or target == ORIGIN,
                      held_for_inspection=hold, tolerance_mm=tolerance_mm,
                      simulated_release=self.lower and not self.simulate_grip,
                      simulated_grip=self.lower and self.simulate_grip,
                      physical_grasp_completed=False, physical_place_completed=False)
        self.results.append(result)
        self.record('ring_cycle_completed', **result)

    def ring_correction_target(self, arm, offset):
        # Keep local correction in firmware's small-motion range.
        limited = offset * min(1., 3 / np.linalg.norm(offset))
        delta = self.calibration.world_point([arm['yaw_cdeg'], arm['reach_cdeg']], limited)
        correction = self.calibration.target(delta, local_correction=True,
                                             follow_controller=self.follow_controller)
        if abs(correction[1] - arm['yaw_cdeg']) > 270:
            correction[1] = arm['yaw_cdeg'] + int(math.copysign(270, correction[1] - arm['yaw_cdeg']))
        return correction

    def run(self, order, test_id):
        if self.real_tray:
            return self.run_real_tray(order, test_id)
        if self.reuse_ready_origin:
            self.origin_health()
            self.record('using_ready_origin')
        elif self.assume_origin:
            self.confirm_origin_software()
            self.origin_health()
        else:
            self.wait_key()
        points = self.observer.observe({1, 2, 3}, all_rings=True, floor=self.clock(),
                                       health=self.origin_health)
        extrapolation_mm = 80. if self.align_tolerance_mm is not None else None
        world = {n: self.calibration.world_point(
            [0, 0], self.calibration.offset(points[n], coarse=True, margin_mm=extrapolation_mm))
            for n in order}
        targets = {n: self.calibration.target(world[n], follow_controller=self.follow_controller) for n in order}
        self.record('all_rings_confirmed', order=order, centers={n: p.tolist() for n, p in points.items()},
                    approach_targets_cdeg=targets)
        self.origin_health()
        if self.clock()-self.observer.acquired_at >= .8:
            raise RuntimeError('原点圆环观测已过期')
        origin_arm = self.client.arm_status()
        # 托盘固件在 work_id=103 未放完前拒绝 CMD_ALIGN；水平对齐测试自动切到 102。
        work_id = 102 if (origin_arm.get('tray_enabled') and not self.lower) else 103
        self.context = test_id, 0, work_id
        self.started = True
        self.client.arm_test_begin(test_id, work_id)
        self.wait_arm('WAIT_VISION', ('PREPARING',), target=ORIGIN)
        for position in order:
            self.cycle(position, world[position], targets[position])
        return dict(order=order, positions=self.results, physical_place_completed=False,
                    final_arm=self.checked_arm())

    def run_station(self, status, order):
        """整车路线模式：在 STM32 自动切入 WAIT_VISION 后，用原点模型逐环放置（103/106 放完回抓，104 仅放置）。"""
        if not self.real_tray or self.origin_model is None:
            raise RuntimeError('整车圆环作业需要 real_tray=True 且加载 origin_model')
        work_id = int(status['work_id'])
        if work_id not in (103, 104, 106):
            raise ValueError(f'圆环放置/回抓仅支持 work_id=103/104/106，当前 {work_id}')
        order = [int(p) for p in order]
        if len(order) != 3 or set(order) != {1, 2, 3}:
            raise ValueError(f'圆环顺序须为 1/2/3 的排列，当前 {order}')
        self.survey_residuals = {}
        self.context = (int(status['route_id']), int(status['point_index']), work_id)
        self.command = 0
        self.results = []
        self.started = True
        ready_arm = self.wait_arm('WAIT_VISION', ('PREPARING',), timeout=20)
        if not ready_arm.get('tray_enabled') or ready_arm.get('tray_uncertain'):
            raise RuntimeError(f'电控托盘未启用或状态不确定: {ready_arm}')
        tray_count = ready_arm.get('tray_count')
        if tray_count != 3:
            raise RuntimeError(f'圆环作业要求托盘满载 3 块，当前 tray_count={tray_count}')

        points = {}
        world = {}
        targets = {}
        init_targets = {}
        placed_items = {}

        def photo_health(expected_state):
            arm = self.checked_arm()
            if arm['state_name'] != expected_state or arm['fault'] or abs(arm['z_cdeg']) > 450:
                raise RuntimeError(f'云台未停稳在可拍照高度 (state={arm["state_name"]}, z_cdeg={arm["z_cdeg"]})')
            return arm

        def _predict_and_cache(position, pixel, arm_state, *, batch_observed=False):
            horiz = [arm_state['yaw_cdeg'], arm_state['reach_cdeg']]
            w = self.origin_model.predict_world(pixel, horizontal_cdeg=horiz)
            t = self.origin_model.predict_target(
                pixel,
                horizontal_cdeg=horiz,
                calibration=self.calibration,
                follow_controller=self.follow_controller,
                radial_offset_mm=self.radial_offset_mm,
                tangent_offset_mm=self.tangent_offset_mm,
                yaw_offset_deg=self.yaw_offset_deg,
            )
            points[position] = pixel
            world[position] = w
            targets[position] = t
            init_targets[position] = list(t)
            self.record('origin_ring_confirmed', position=position, work_id=work_id,
                        pose_cdeg=[arm_state['z_cdeg'], arm_state['yaw_cdeg'], arm_state['reach_cdeg']],
                        center_px=[round(float(v), 2) for v in pixel],
                        world_mm=[round(float(v), 2) for v in w],
                        target_cdeg=t, place_z_cdeg=self.place_z_cdeg,
                        reload_z_cdeg=self.reload_z_cdeg,
                        confirmation_frames=self.observer.confirmation_frames,
                        jitter_px=self.observer.jitter_px,
                        layout_fallback=self.observer.used_layout_fallback,
                        batch_observed=batch_observed)
            return t

        try:
            if self.batch_observe_all:
                obs_all = self.observer.observe(
                    {1, 2, 3}, all_rings=True, floor=self.clock(),
                    health=lambda: photo_health('WAIT_VISION'), timeout=15,
                    layout_fallback_after_s=self.layout_fallback_after_s,
                )
                arm_all = photo_health('WAIT_VISION')
                if self.clock() - self.observer.acquired_at >= 0.8:
                    raise RuntimeError('三环初始批量观测已过期')
                for pos in order:
                    _predict_and_cache(pos, obs_all[pos], arm_all, batch_observed=True)

            for idx, position in enumerate(order):
                reobserved = False
                if position in targets:
                    pixel = points[position]
                    t = targets[position]
                else:
                    expected_state = 'WAIT_VISION' if idx == 0 else 'PLACED'
                    floor = self.clock() + (0.15 if idx > 0 else 0.0)
                    obs = self.observer.observe(
                        {position}, all_rings=False, floor=floor,
                        health=lambda st=expected_state: photo_health(st), timeout=15,
                        layout_fallback_after_s=self.layout_fallback_after_s,
                    )
                    arm = photo_health(expected_state)
                    if self.clock() - self.observer.acquired_at >= 0.8:
                        raise RuntimeError(f'圆环 {position} 观测已过期')
                    pixel = obs[position]
                    t = _predict_and_cache(position, pixel, arm, batch_observed=False)
                    reobserved = (idx > 0)
                placed = self.place_to_ring(position, t, tray_count)
                tray_count = placed['tray_count']
                item = dict(
                    position=position,
                    center_px=pixel.tolist(),
                    place_target_cdeg=[self.place_z_cdeg, t[1], t[2]],
                    placed_tray_count=tray_count,
                    reobserved_before_place=reobserved,
                    reloaded=False,
                    physical_place_completed=True,
                )
                self.results.append(item)
                placed_items[position] = item
            if self.reload_after_place:
                for position in order:
                    picked = self.reload_from_ring(position, targets[position], tray_count)
                    tray_count = picked['tray_count']
                    placed_items[position].update(
                        reloaded=True,
                        reload_z_cdeg=self.reload_z_cdeg,
                        reload_tray_count=tray_count,
                    )
        finally:
            completed_order = [p for p in order if p in points]
            if completed_order:
                self.save_coordinates_csv(
                    completed_order, points, init_targets, targets,
                    use_survey=False, placed_items=placed_items, append_history=True,
                )

        self.command += 1
        self.client.arm_finish(*self.context, self.command)
        final_arm = self.wait_arm('READY_LEAVE', ('PARKING',), timeout=40)
        expected_final_count = 3 if self.reload_after_place else 0
        if final_arm.get('tray_count') != expected_final_count:
            raise RuntimeError(f'结束时托盘计数异常：期望 {expected_final_count}，实际 {final_arm.get("tray_count")}')
        result = dict(
            mode='full_competition_work',
            station='processing' if self.reload_after_place else 'storage_round1',
            route_id=self.context[0],
            point_index=self.context[1],
            work_id=work_id,
            order=order,
            positions=list(self.results),
            reloaded=self.reload_after_place,
            arm_parked=True,
            physical_place_completed=True,
            physical_grasp_completed=bool(self.reload_after_place),
            final_arm=final_arm,
        )
        self.record('ring_station_completed', **result)
        return result


def ensure_camera_free(source):
    path = Path(source).resolve(strict=True)
    probe = subprocess.run(['fuser', str(path)], capture_output=True, text=True)
    if probe.returncode != 1 or probe.stderr.strip():
        raise RuntimeError(f'无法确认相机空闲，请检查 {path} 的占用')


def load_floor_calibration(path, camera, *, lower, confirmed_downstroke_mm=None):
    try:
        data = json.loads(path.read_text())
    except FileNotFoundError as exc:
        raise ValueError(
            f'缺少放置区地面标定 {path}。请根据 config/arm_ring_floor.example.json 填入实测数据。'
            '暂时可用 --vision-only 检查圆环编号和环心。') from exc
    except (OSError, UnicodeError, ValueError) as exc:
        raise ValueError(f'无法读取地面标定 {path}：{exc}') from exc
    if not isinstance(data, dict):
        raise ValueError('放置区地面标定须为 JSON 对象')
    try:
        return FloorCalibration(data, camera, lower=lower,
                                confirmed_downstroke_mm=confirmed_downstroke_mm)
    except (KeyError, TypeError, ValueError, np.linalg.LinAlgError, cv2.error) as exc:
        raise ValueError(f'放置区地面标定 {path} 无效：{exc}') from exc


def run_live(args, order, config, calibration):
    size = [config.width, config.height]
    camera = Camera(config)
    height_probe = getattr(args, 'probe_placement_height', False)
    pipeline = SimpleNamespace(camera=camera, qr_camera=camera, material_detector=None,
                               ring_detector=PlacementRings(size, allow_partial_edge=height_probe))
    fast_obs = bool(args.real_tray or args.fast)
    label_alignment = getattr(args, 'label_alignment', False)
    source = FrameStreamer(camera, pipeline, enable_materials=False, enable_qr=False,
                           preview_enabled=bool(args.vision_only or args.real_tray or height_probe),
                           retain_ring_frames=label_alignment or height_probe,
                           preview_width=config.width, draw_overlay=False,
                           detect_interval=.05 if fast_obs else .12)
    observer = RingObserver(source.get_state, size,
                            confirm_frames=3 if fast_obs else 4,
                            confirm_span_s=.08 if fast_obs else .25,
                            poll_sleep=.02 if fast_obs else .04)
    with (Path(tempfile.gettempdir())/f'robot-preview-start-{os.getuid()}.lock').open('a') as lock, ExitStack() as restore:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if not args.vision_only:
            status = subprocess.run(['systemctl', '--user', 'is-active', 'competition-button.service'],
                                    capture_output=True, text=True)
            if status.stdout.strip() not in ('inactive', 'failed'):
                raise RuntimeError('正式比赛按键服务仍在占用，请停车后退出正式模式')
        if args.auto_calibrate or args.take_devices:
            for service in ('chassis-button.service', 'material-vision.service'):
                if subprocess.run(['systemctl', '--user', 'is-active', '--quiet', service],
                                  check=False).returncode == 0:
                    restore.callback(subprocess.run, ['systemctl', '--user', 'start', service], check=True)
                    subprocess.run(['systemctl', '--user', 'stop', service], check=True)
        if not args.vision_only:
            status = subprocess.run(['systemctl', '--user', 'is-active', 'chassis-button.service'],
                                    capture_output=True, text=True)
            if status.stdout.strip() not in ('inactive', 'failed'):
                raise RuntimeError('请在停车后先停止底盘按键服务，再执行独立圆环试验')
        ensure_camera_free(config.source)
        source.start()
        try:
            if args.vision_only:
                try:
                    wanted = {args.inspect_position} if args.inspect_position else {1, 2, 3}
                    points = observer.observe(wanted, all_rings=not args.inspect_position,
                                              floor=time.monotonic())
                finally:
                    jpeg = source.get_jpeg()
                    if jpeg:
                        (args.output/'camera.jpg').write_bytes(jpeg)
                return dict(order=order, centers_px={n: p.tolist() for n, p in points.items()},
                            confirmation_frames=observer.confirmation_frames, confirmation_span_s=observer.span_s,
                            jitter_px=observer.jitter_px, physical_place_completed=False, motion_sent=False)
            import serial
            with serial.Serial(args.port, 115200, timeout=.02, write_timeout=1, exclusive=True) as port:
                client = ElectricalClient(port)
                if args.auto_calibrate:
                    from tools.arm_ring_calibrate import RingCalibrationTrial
                    trial = RingCalibrationTrial(client, args.output, observer, config, args.calibration,
                                                 trial_limit=args.trial_tolerance_mm, reference_capture=args.reference_capture)
                elif height_probe:
                    from tools.arm_ring_height_probe import RingHeightProbe, SequentialRingHeightProbe
                    sequential = getattr(args, 'sequential_origin', False)
                    probe = SequentialRingHeightProbe if sequential else RingHeightProbe
                    extra = dict(task_code=args.task_code, station=args.station) if sequential else {}
                    trial = probe(client, args.output, calibration, observer,
                                            get_frame=source.get_ring_frame,
                                            get_preview_frame=source.get_preview_frame,
                                            positions=args.probe_rings, reference_pixel=args.placement_reference_px,
                                            max_corrections=args.max_corrections, **extra)
                elif label_alignment:
                    from tools.arm_ring_label import RingLabelTrial
                    trial = RingLabelTrial(client, args.output, calibration, observer,
                                           get_frame=source.get_ring_frame,
                                           max_corrections=args.max_corrections)
                else:
                    def save_ring_snapshot(path, detected_points, summary):
                        jpeg = source.get_jpeg()
                        if not jpeg:
                            return
                        img = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
                        if img is None:
                            return
                        for pos, pt in sorted(detected_points.items()):
                            cx, cy = round(float(pt[0])), round(float(pt[1]))
                            cv2.drawMarker(img, (cx, cy), (0, 255, 0), cv2.MARKER_CROSS, 24, 2)
                            info = summary.get(pos, {})
                            label = f"#{pos} ({cx},{cy}) y={info.get('yaw_deg','')} r={info.get('reach_mm','')}mm"
                            cv2.putText(img, label, (max(5, cx - 80), max(25, cy - 16)),
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
                        cv2.imwrite(str(path), img)

                    trial = RingTrial(client, args.output, calibration, observer,
                                      lower=args.lower, simulate_grip=args.simulate_grip,
                                      reuse_ready_origin=args.reuse_ready_origin,
                                      assume_origin=args.assume_origin,
                                      real_tray=args.real_tray,
                                      place_z_cdeg=args.place_z_cdeg,
                                      reload_z_cdeg=args.reload_z_cdeg,
                                      reload_after_place=not args.no_reload,
                                      align_tolerance_mm=args.align_tolerance_mm,
                                      max_corrections=args.max_corrections,
                                      radial_offset_mm=args.radial_offset_mm,
                                      tangent_offset_mm=args.tangent_offset_mm,
                                      yaw_offset_deg=args.yaw_offset_deg,
                                      ring_spacing_mm=args.ring_spacing_mm,
                                      survey_before_place=not args.no_survey,
                                      survey_tolerance_mm=args.survey_tolerance_mm,
                                      reobserve_between_places=not args.no_reobserve_between_places,
                                      origin_model=getattr(args, 'loaded_origin_model', None),
                                      save_snapshot=save_ring_snapshot if args.real_tray else None)
                try:
                    return trial.run(order, int(time.time()))
                except BaseException as exc:
                    trial.record('failed', reason=str(exc), completed_positions=trial.results)
                    if trial.started and (not args.real_tray or isinstance(exc, KeyboardInterrupt)):
                        try:
                            trial.client.stop(0)
                        except Exception as stop_error:
                            trial.record('stop_unconfirmed', reason=str(stop_error))
                    raise
        finally:
            source.stop()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    ordering = parser.add_mutually_exclusive_group()
    ordering.add_argument('--positions', help='放置顺序，例如 231')
    ordering.add_argument('--task-code', help='完整任务码 CCC+PPP+CCC+PPP')
    ordering.add_argument('--inspect-position', type=int, choices=(1, 2, 3),
                          help='只检查一个圆环，可用于视觉验证或自动标定试验')
    parser.add_argument('--station', choices=('batch1', 'batch2-processing'))
    parser.add_argument('--output', type=Path)
    inputs = parser.add_mutually_exclusive_group(required=True)
    inputs.add_argument('--image', type=Path, help='只回放图片，不做连续帧确认或控制')
    inputs.add_argument('--camera-config', type=Path)
    parser.add_argument('--vision-only', action='store_true', help='只确认三个编号和环心，不打开串口')
    parser.add_argument('--port')
    parser.add_argument('--calibration', type=Path)
    parser.add_argument('--auto-calibrate', action='store_true',
                        help='水平采样地面标定，验证后保存到 --calibration 并测试水平对齐')
    parser.add_argument('--take-devices', action='store_true',
                        help='停车后使用：试验期间独占串口和相机，退出后恢复原服务')
    parser.add_argument('--reuse-ready-origin', action='store_true',
                        help='仅在已按新 KEY 且未移动的预检重试中复用有效 READY 原点')
    parser.add_argument('--trial-tolerance-mm', type=float, choices=(1., 3.), default=1.,
                        help='自动标定严格验算失败时，可显式使用 3 mm 做水平对照')
    parser.add_argument('--reference-samples', type=Path,
                        help='同一相机和云台上一次已验收的标定日志，补足地面覆盖')
    parser.add_argument('--check-calibration', action='store_true',
                        help='只检查地面标定文件，无需停止服务或连接主控')
    action = parser.add_mutually_exclusive_group()
    action.add_argument('--simulate-release', action='store_true',
                        help='对齐后执行固件固定下降和抬升，模拟松爪')
    action.add_argument('--simulate-grip', action='store_true',
                        help='对齐后实际下降和抬升，中间只模拟夹取')
    action.add_argument('--real-tray', action='store_true',
                        help='真实托盘模式：从 READY_LEAVE/READY 满盘直接切入，按序放置到数字圆环并抓回托盘')
    action.add_argument('--label-alignment', action='store_true',
                        help='等待新 KEY，采集原点三环和水平到位误差，只移动云台水平轴')
    action.add_argument('--probe-placement-height', action='store_true',
                        help='空爪对齐首个环，实降 142 mm 拍照，再抬升回原点')
    parser.add_argument('--confirmed-probe-clearance-mm', type=int, choices=(142,),
                        help='操作者确认本轮所选圆环周围具备 142 mm 空爪下降净空')
    parser.add_argument('--probe-rings', help='本轮需实降测量的环号，例如 13，默认仅测顺序中的首个环')
    parser.add_argument('--sequential-origin', action='store_true',
                        help='按任务顺序逐个从拍照原点计算环心，到低位打标后回原点')
    parser.add_argument('--placement-reference-px', type=float, nargs=2, metavar=('X', 'Y'),
                        help='低位以原图指定参考像素做闭环对齐')
    parser.add_argument('--no-reload', action='store_true',
                        help='配合 --real-tray 使用：放完 3 块后不回抓（用于暂存区 work_id=104）')
    parser.add_argument('--place-z-cdeg', type=int, default=DEFAULT_PLACE_Z_CDEG,
                        help=f'真实托盘放置释放 Z 绝对角度（默认 {DEFAULT_PLACE_Z_CDEG}，即 -142 mm）')
    parser.add_argument('--reload-z-cdeg', type=int, default=None,
                        help='真实托盘回抓 Z 绝对角度（默认与 --place-z-cdeg 一致）')
    parser.add_argument('--radial-offset-mm', type=float, default=0.,
                        help='整体径向（前后）微调偏置，单位 mm，正值向外伸、负值向内收')
    parser.add_argument('--tangent-offset-mm', type=float, default=0.,
                        help='整体切向（左右）微调偏置，单位 mm')
    parser.add_argument('--yaw-offset-deg', type=float, default=0.,
                        help='整体云台旋转偏航微调偏置，单位 deg')
    parser.add_argument('--ring-spacing-mm', type=float, default=0.,
                        help='可选：强制按固定相邻环中心距（mm）缩放地面标定，默认 0 关闭（严格使用实测标定矩阵）')
    parser.add_argument('--no-survey', action='store_true',
                        help='关闭满盘放置前的近景闭环逐环精对准')
    parser.add_argument('--survey-tolerance-mm', type=float, default=1.5,
                        help='满盘放置前近景闭环精对准容差（默认 1.5 mm）')
    parser.add_argument('--no-reobserve-between-places', action='store_true',
                        help='关闭每次放完回到 PLACED 后重拍下一目标环并重算坐标')
    parser.add_argument('--origin-model', type=Path,
                        help='原点一步到位运动学预测模型 JSON（配合 --real-tray 使用，从拍照原点直接计算放置目标并跳过近景巡检）')
    parser.add_argument('--assume-origin', action='store_true',
                        help='操作者已将云台摆在原点，免按 KEY 直接软件确认原点并开始运行')
    parser.add_argument('--fast', action='store_true',
                        help='启用 2 帧快速观测确认（--real-tray 默认已开启）')
    parser.add_argument('--align-tolerance-mm', type=float, default=None,
                        help='水平/模拟模式下单环视觉容差（mm），默认沿用标定门槛')
    parser.add_argument('--max-corrections', type=int, default=6,
                        help='水平/模拟模式下每环最大微调次数（默认 6，轻量模式可设 1）')
    parser.add_argument('--confirmed-downstroke-mm', type=int, choices=(FIXED_DROP_MM,),
                        help='操作者实测确认本轮三处均可下降的固件行程，单位 mm')
    args = parser.parse_args()
    args.lower = args.simulate_release or args.simulate_grip
    if args.sequential_origin and (not args.probe_placement_height or not args.placement_reference_px):
        parser.error('逐环打标须指定低位测试和参考像素')
    if (args.label_alignment or args.probe_placement_height) and (
            not (args.positions or (args.sequential_origin and args.task_code))
            or args.image or args.vision_only or args.check_calibration
            or args.auto_calibrate or args.reuse_ready_origin or args.fast
            or not 0 <= args.max_corrections <= 6):
        parser.error('打标需用 --positions 与连续新帧，等待新 KEY，微调次数为 0 至 6')
    if args.probe_placement_height != (args.confirmed_probe_clearance_mm == 142):
        parser.error('低位拍照试验须显式确认 142 mm 行程净空')
    if (args.probe_rings or args.placement_reference_px) and not args.probe_placement_height:
        parser.error('实降环号和参考像素仅用于低位取景')
    if args.probe_rings and (any(n not in '123' for n in args.probe_rings)
                            or len(set(args.probe_rings)) != len(args.probe_rings)):
        parser.error('实降环号须为不重复的 1、2、3')
    if args.no_reload and not args.real_tray:
        parser.error('--no-reload 仅配合 --real-tray 使用')
    if args.origin_model and not (args.real_tray or args.check_calibration):
        parser.error('--origin-model 仅配合 --real-tray 或 --check-calibration 使用')
    if args.real_tray and (args.image or args.vision_only or args.check_calibration or args.auto_calibrate):
        parser.error('--real-tray 仅用于真实托盘放置与回抓运行')
    if args.reuse_ready_origin and (args.image or args.vision_only or args.check_calibration or args.auto_calibrate):
        parser.error('--reuse-ready-origin 仅用于地面标定完成后的独立运动试验')
    if args.confirmed_downstroke_mm is not None and not args.lower:
        parser.error('--confirmed-downstroke-mm 适用于夹爪模拟试验')
    if args.take_devices and (args.image or args.vision_only or args.check_calibration):
        parser.error('--take-devices 用于独立云台运动试验')
    if args.inspect_position and (args.station or not (args.auto_calibrate or args.vision_only)):
        parser.error('--inspect-position 用于单环视觉验证或自动标定试验')
    if args.reference_samples and not args.auto_calibrate:
        parser.error('--reference-samples 仅用于自动标定')
    if args.trial_tolerance_mm != 1 and not args.auto_calibrate:
        parser.error('--trial-tolerance-mm 仅用于自动标定')
    if args.auto_calibrate and (args.image or args.vision_only or args.check_calibration or args.lower):
        parser.error('--auto-calibrate 仅用于独立水平标定和对齐')
    if args.check_calibration:
        if (not args.camera_config or not args.calibration or args.vision_only or args.port
                or args.positions or args.task_code or args.station or args.output):
            parser.error('--check-calibration 须指定 --camera-config、--calibration，可加夹爪模拟选项')
    elif args.output is None or not (args.positions or args.task_code or args.inspect_position):
        parser.error('试验须指定 --output 和放置点顺序')
    elif args.image or args.vision_only:
        if args.lower or args.port or args.calibration:
            parser.error('视觉检查不使用串口、标定文件或下降选项')
    elif not args.port or not args.calibration:
        parser.error('运动试验须指定 --port 和实测地面 --calibration')
    try:
        config = load_config(args.camera_config).camera if args.camera_config else None
        if args.placement_reference_px and not all(
                0 <= p < size for p, size in zip(args.placement_reference_px, (config.width, config.height))):
            raise ValueError('低位参考点必须在原图内')
        if args.auto_calibrate and args.calibration.exists():
            raise ValueError(f'标定文件已存在，不自动覆盖：{args.calibration}')
        calibration = (load_floor_calibration(args.calibration, config, lower=args.lower,
                                              confirmed_downstroke_mm=args.confirmed_downstroke_mm)
                       if args.calibration and not args.auto_calibrate else None)
        args.loaded_origin_model = None
        if args.origin_model:
            from tools.arm_ring_predict import load_origin_model
            args.loaded_origin_model = load_origin_model(args.origin_model, camera=config)
        if args.check_calibration:
            if args.loaded_origin_model is not None:
                print('放置区地面标定及原点预测模型检查通过')
            else:
                print('放置区地面标定文件检查通过')
            return
        args.reference_capture = None
        if args.reference_samples:
            with args.reference_samples.open() as log:
                rows = [json.loads(line) for line in log]
            records = [r for r in rows if r.get('event') == 'floor_calibration_capture_complete']
            if len(records) != 1 or not any(r.get('event') == 'floor_calibration_saved' for r in rows):
                raise ValueError('参考日志须包含一组通过验算并保存的采样')
            args.reference_capture = records[0]
        order = ([args.inspect_position] if args.inspect_position else
                 placement_order(args.positions, args.task_code, args.station))
        if args.sequential_origin and args.probe_rings:
            remaining = [int(position) for position in args.probe_rings]
            if order[-len(remaining):] != remaining:
                raise ValueError('逐环补测须按原任务顺序填写剩余环号')
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    args.output.mkdir(parents=True, exist_ok=False)
    if args.image:
        frame = cv2.imread(str(args.image))
        if frame is None:
            parser.error('无法读取回放图片')
        result = dict(order=order, candidates=[asdict(r) for r in
                      PlacementRings(frame.shape[1::-1]).detect(frame)], motion_sent=False)
    else:
        result = run_live(args, order, config, calibration)
    text = json.dumps(result, ensure_ascii=False, indent=2)
    (args.output/'result.json').write_text(text+'\n')
    print(text)


if __name__ == '__main__':
    main()
