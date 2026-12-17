"""暂存区第二轮同色物料码垛试验工具。

在拍照原点 (Z=0) 按任务码第 3 组颜色顺序逐个识别底层同色物料的贴地底面圆心，
直接复用一轮标定好的 OriginPlacementModel（仿射 + 径向畸变）计算水平目标，
并在码垛高度（默认 85 mm / -76500 cdeg）依次将托盘中同色物料码垛到对应底层物料上方。
"""
import argparse
from contextlib import ExitStack
import csv
from dataclasses import asdict, dataclass
import fcntl
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import threading
import time

import cv2
import numpy as np

from pi_vision.camera import Camera
from pi_vision.config import load_config
from pi_vision.detectors.hsv_material_detector import HSVMaterialDetector
from pi_vision.hsv_profile import load_profile, validate_profile
from pi_vision.task_confirmation import parse_competition_task
from tools.arm_ring_predict import load_origin_model
from tools.arm_ring_trial import (
    ARM_Z_MIN_CDEG,
    RingTrial,
    ensure_camera_free,
    load_floor_calibration,
)
from tools.turntable_work import COLORS

DEFAULT_STACK_Z_CDEG = -76500  # 85 mm (145 mm 落地放置 - 60 mm 底层物料净高)


@dataclass(frozen=True)
class StackBaseCandidate:
    color_id: int
    color_name: str
    center_x: float
    center_y: float
    base_radius_px: float
    fit_residual_px: float
    contour_area: float
    method: str


def parse_stack_colors(colors=None, task_code=None):
    """解析第二轮码垛颜色顺序：支持 3 位颜色码（如 321 / 516）或完整四组任务码（取第 3 组）。"""
    if bool(colors) == bool(task_code):
        raise ValueError('须指定 --colors（3位颜色顺序，如 321）或 --task-code（完整四组任务码）之一')
    if task_code:
        parsed = parse_competition_task(task_code)
        order = [int(c) for c in parsed.group3]
    else:
        raw = str(colors).strip()
        if len(raw) != 3 or any(c not in '123456' for c in raw) or len(set(raw)) != 3:
            raise ValueError('码垛颜色顺序须为 3 个互不相同的颜色编号（1红 2黄 3蓝 4绿 5黑 6浅蓝），例如 321 或 516')
        order = [int(c) for c in raw]
    return order


def _fit_circle_kasa(pts):
    x, y = pts[:, 0], pts[:, 1]
    design = np.column_stack([2.0 * x, 2.0 * y, np.ones_like(x)])
    rhs = x * x + y * y
    coeffs, _, _, _ = np.linalg.lstsq(design, rhs, rcond=None)
    cx, cy = float(coeffs[0]), float(coeffs[1])
    radius = math.sqrt(max(1.0, float(coeffs[2]) + cx * cx + cy * cy))
    residuals = np.abs(np.hypot(x - cx, y - cy) - radius)
    return cx, cy, radius, float(np.median(residuals))


def fit_cone_base_circle(contour, frame_shape, *, min_radius_px=38.0, max_radius_px=95.0):
    """利用相机光心向内侧投影提取圆台贴地底面圆弧，拟合底面圆心。"""
    pts = contour.reshape(-1, 2).astype(float)
    if len(pts) < 30:
        return None
    h, w = frame_shape[:2]
    opt_x, opt_y = w * 0.5, h * 0.5
    cx0, cy0 = float(pts[:, 0].mean()), float(pts[:, 1].mean())
    dx_in, dy_in = opt_x - cx0, opt_y - cy0
    norm = math.hypot(dx_in, dy_in)
    ux, uy = (0.0, -1.0) if norm < 1e-3 else (dx_in / norm, dy_in / norm)
    proj = (pts[:, 0] - cx0) * ux + (pts[:, 1] - cy0) * uy
    base_pts = pts[proj > np.percentile(proj, 40)]
    if len(base_pts) < 20:
        return None
    cx, cy, radius, med = _fit_circle_kasa(base_pts)
    for _ in range(4):
        dist = np.abs(np.hypot(base_pts[:, 0] - cx, base_pts[:, 1] - cy) - radius)
        inliers = base_pts[dist <= max(2.0, float(np.percentile(dist, 70)))]
        if len(inliers) < 20:
            break
        cx, cy, radius, med = _fit_circle_kasa(inliers)
    if not (min_radius_px <= radius <= max_radius_px and med <= 5.0):
        return None
    if not (0 <= cx < w and 0 <= cy < h):
        return None
    return cx, cy, radius, med


class StackBaseDetector:
    """6 色底层物料贴地圆心检测器，复用 HSVMaterialDetector 的 6 色配置与深/浅蓝分离逻辑。"""

    def __init__(self, profile=None, *, min_area_px=4500.0, max_area_px=75000.0):
        self.profile = validate_profile(profile)
        self.hsv_detector = HSVMaterialDetector(profile=self.profile)
        self.min_area_px = float(min_area_px)
        self.max_area_px = float(max_area_px)

    def _color_mask(self, hsv, color_id):
        band_id = 3 if color_id == 6 else color_id
        mask = np.zeros(hsv.shape[:2], np.uint8)
        for low, high in self.profile['bands'][band_id]:
            low_arr = np.array(low, dtype=np.int32)
            high_arr = np.array(high, dtype=np.int32)
            # 暂存区俯拍时蓝色/红色/绿色圆台底面阴影处亮度偏低，适度放宽 V 下限以保留完整贴地圆弧。
            if color_id == 3:
                low_arr[1] = min(low_arr[1], 45)
                low_arr[2] = min(low_arr[2], 15)
            elif color_id == 1:
                low_arr[1] = min(low_arr[1], 70)
                low_arr[2] = min(low_arr[2], 40)
            elif color_id == 2:
                low_arr[1] = min(low_arr[1], 65)
                low_arr[2] = min(low_arr[2], 60)
            elif color_id == 4:
                low_arr[1] = min(low_arr[1], 55)
                low_arr[2] = min(low_arr[2], 35)
            mask |= cv2.inRange(hsv, low_arr.astype(np.uint8), high_arr.astype(np.uint8))
        return mask

    def detect(self, frame, *, requested_color=None):
        if frame is None or frame.size == 0:
            return []
        hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
        target_colors = [int(requested_color)] if requested_color is not None else [1, 2, 3, 4, 5, 6]
        k5 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        k_black_open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (11, 11))
        found = []
        processed_bands = set()
        for color_id in target_colors:
            band_id = 3 if color_id == 6 else color_id
            if band_id in processed_bands and requested_color is None:
                continue
            processed_bands.add(band_id)
            mask = self._color_mask(hsv, color_id if requested_color is not None else band_id)
            if band_id == 5:
                # 黑色圆环线宽仅约 3-4 px，用 11x11 椭圆开运算彻底滤除印刷环线，保留实心黑色物料。
                mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k_black_open)
                mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k5)
            elif band_id == 3:
                mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k5)
                mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k5)
            else:
                mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k5)
                mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k5)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
            if band_id == 3:
                regions = self.hsv_detector._blue_regions(frame, hsv, mask, contours)
            else:
                regions = [(band_id, c) for c in contours]
            for det_color, contour in regions:
                if requested_color is not None and det_color != int(requested_color):
                    continue
                area = float(cv2.contourArea(contour))
                if not (self.min_area_px <= area <= self.max_area_px):
                    continue
                x, y, w, h = cv2.boundingRect(contour)
                if min(w, h) <= 0 or max(w, h) / min(w, h) > 2.2:
                    continue
                hull_area = float(cv2.contourArea(cv2.convexHull(contour)))
                solidity = area / hull_area if hull_area > 0 else 0.0
                fill = area / float(w * h)
                if solidity < 0.72 or fill < 0.45:
                    continue
                fitted = fit_cone_base_circle(contour, frame.shape)
                if fitted is not None:
                    cx, cy, r_px, med = fitted
                    method = 'floor_base_arc'
                else:
                    moments = cv2.moments(contour)
                    if moments['m00'] <= 0:
                        continue
                    cx = float(moments['m10'] / moments['m00'])
                    cy = float(moments['m01'] / moments['m00'])
                    r_px = math.sqrt(area / math.pi)
                    med = 99.0
                    method = 'centroid_fallback'
                found.append(StackBaseCandidate(
                    color_id=int(det_color),
                    color_name=COLORS.get(int(det_color), str(det_color)),
                    center_x=cx,
                    center_y=cy,
                    base_radius_px=r_px,
                    fit_residual_px=med,
                    contour_area=area,
                    method=method,
                ))
        return found


class StackObserver:
    """多帧确认指定颜色的底层物料贴地圆心，逻辑与 RingObserver 一致。"""

    def __init__(self, source, detector, *, confirm_frames=3, confirm_span_s=.15,
                 poll_sleep=.04, clock=time.monotonic, sleep=time.sleep):
        self.source = source
        self.detector = detector
        self.confirm_frames = confirm_frames
        self.confirm_span_s = confirm_span_s
        self.poll_sleep = poll_sleep
        self.clock = clock
        self.sleep = sleep
        self.frames = 0
        self.span_s = 0.0
        self.jitter_px = 0.0
        self.acquired_at = 0.0
        self.last_frame = None
        self.last_candidate = None

    def observe_color(self, color_id, *, floor, timeout=15.0, health=None, allow_centroid_after_s=3.0):
        started = self.clock()
        deadline = started + timeout
        samples = []
        last_seq = None
        last_count = 0
        last_method = None
        while self.clock() < deadline:
            if health is not None:
                health()
            captured = self.source.latest()
            if captured is None or captured[0] == last_seq or captured[1] < floor:
                self.sleep(self.poll_sleep)
                continue
            last_seq, acquired, frame = captured
            candidates = self.detector.detect(frame, requested_color=color_id)
            last_count = len(candidates)
            if len(candidates) != 1:
                samples.clear()
                self.sleep(self.poll_sleep)
                continue
            cand = candidates[0]
            last_method = cand.method
            allow_fallback = (
                allow_centroid_after_s is not None
                and (self.clock() - started) >= float(allow_centroid_after_s)
            )
            if cand.method != 'floor_base_arc' and not allow_fallback:
                samples.clear()
                self.sleep(self.poll_sleep)
                continue
            samples.append((acquired, np.array([cand.center_x, cand.center_y], dtype=float), cand))
            if len(samples) > self.confirm_frames:
                samples.pop(0)
            if len(samples) == self.confirm_frames:
                span = samples[-1][0] - samples[0][0]
                pts = np.asarray([s[1] for s in samples], dtype=float)
                mean_pt = pts.mean(axis=0)
                jitter = float(np.max(np.linalg.norm(pts - mean_pt, axis=1)))
                if span >= self.confirm_span_s and jitter <= 4.0:
                    self.frames = len(samples)
                    self.span_s = span
                    self.jitter_px = jitter
                    self.acquired_at = samples[-1][0]
                    self.last_frame = frame.copy()
                    self.last_candidate = cand
                    return mean_pt, cand
            self.sleep(self.poll_sleep)
        cname = COLORS.get(color_id, str(color_id))
        raise TimeoutError(
            f'未能在时限内稳定识别到唯一 {color_id}({cname}) 色底层物料（最近帧检测到 {last_count} 个候选，method={last_method}）')

    def observe_colors_batch(self, color_order, *, floor, timeout=15.0, health=None, allow_centroid_after_s=3.0):
        """在原点无遮挡状态下，用同一批相机帧一次性多帧确认所有目标颜色的底层物料圆心。"""
        order = [int(c) for c in color_order]
        started = self.clock()
        deadline = started + timeout
        samples_by_color = {cid: [] for cid in order}
        confirmed = {}
        last_seq = None
        last_counts = {cid: 0 for cid in order}
        last_methods = {cid: None for cid in order}
        while self.clock() < deadline:
            if health is not None:
                health()
            captured = self.source.latest()
            if captured is None or captured[0] == last_seq or captured[1] < floor:
                self.sleep(self.poll_sleep)
                continue
            last_seq, acquired, frame = captured
            allow_fallback = (
                allow_centroid_after_s is not None
                and (self.clock() - started) >= float(allow_centroid_after_s)
            )
            for cid in order:
                if cid in confirmed:
                    continue
                candidates = self.detector.detect(frame, requested_color=cid)
                last_counts[cid] = len(candidates)
                if len(candidates) != 1:
                    samples_by_color[cid].clear()
                    continue
                cand = candidates[0]
                last_methods[cid] = cand.method
                if cand.method != 'floor_base_arc' and not allow_fallback:
                    samples_by_color[cid].clear()
                    continue
                buf = samples_by_color[cid]
                buf.append((acquired, np.array([cand.center_x, cand.center_y], dtype=float), cand))
                if len(buf) > self.confirm_frames:
                    buf.pop(0)
                if len(buf) == self.confirm_frames:
                    span = buf[-1][0] - buf[0][0]
                    pts = np.asarray([s[1] for s in buf], dtype=float)
                    mean_pt = pts.mean(axis=0)
                    jitter = float(np.max(np.linalg.norm(pts - mean_pt, axis=1)))
                    if span >= self.confirm_span_s and jitter <= 4.0:
                        confirmed[cid] = (mean_pt, cand, jitter)
                        self.frames = len(buf)
                        self.span_s = span
                        self.jitter_px = jitter
                        self.acquired_at = buf[-1][0]
                        self.last_frame = frame.copy()
                        self.last_candidate = cand
            if len(confirmed) == len(order):
                return confirmed
            self.sleep(self.poll_sleep)
        missing = [
            f'{cid}({COLORS.get(cid, str(cid))}):count={last_counts[cid]},method={last_methods[cid]}'
            for cid in order if cid not in confirmed
        ]
        raise TimeoutError('未能在时限内一次性稳定识别全部底层物料：' + '; '.join(missing))


class StackTrial(RingTrial):
    """暂存区第二轮同色码垛流程：逐色/批量原点识别底层底座 -> 复用原点模型 -> work_id=104(独立)/107(整车) 依次码垛。"""

    def __init__(self, client, output, calibration, stack_observer, origin_model, *,
                 work_id=104, assume_origin=True, place_z_cdeg=DEFAULT_STACK_Z_CDEG,
                 radial_offset_mm=0.0, tangent_offset_mm=0.0, yaw_offset_deg=0.0,
                 batch_observe_all=False, allow_centroid_after_s=3.0,
                 save_snapshot=None, **timing):
        super().__init__(
            client, output, calibration, None,
            lower=False, simulate_grip=False,
            reuse_ready_origin=False, assume_origin=assume_origin,
            real_tray=True, place_z_cdeg=place_z_cdeg,
            reload_z_cdeg=place_z_cdeg, reload_after_place=False,
            radial_offset_mm=radial_offset_mm, tangent_offset_mm=tangent_offset_mm,
            yaw_offset_deg=yaw_offset_deg, origin_model=origin_model,
            save_snapshot=save_snapshot, **timing,
        )
        if work_id not in (104, 107):
            raise ValueError(f'暂存区码垛 work_id 须为 104 或 107，当前 {work_id}')
        self.work_id = int(work_id)
        self.stack_observer = stack_observer
        self.batch_observe_all = bool(batch_observe_all)
        self.allow_centroid_after_s = (
            None if allow_centroid_after_s is None else float(allow_centroid_after_s)
        )

    def _save_stack_csv(self, records):
        path = self.output / 'stack_coordinates.csv'
        fields = [
            'slot', 'color_id', 'color_name', 'obs_z_cdeg', 'obs_yaw_cdeg', 'obs_reach_cdeg',
            'base_u_px', 'base_v_px', 'base_radius_px', 'fit_residual_px',
            'world_x_mm', 'world_y_mm', 'target_yaw_cdeg', 'target_reach_cdeg', 'place_z_cdeg',
            'target_yaw_deg', 'target_reach_mm',
        ]
        with path.open('w', newline='', encoding='utf-8') as f:
            writer = csv.DictWriter(f, fieldnames=fields)
            writer.writeheader()
            writer.writerows(records)
        return path

    def run_stack(self, color_order, test_id):
        if len(color_order) != 3 or len(set(color_order)) != 3:
            raise ValueError('码垛颜色顺序须包含 3 个互不相同的颜色')
        work_id = self.work_id  # 暂存第二次 107（或兼容暂存第一次 104，不回抓）
        initial = self.client.arm_status()
        if self.assume_origin:
            if initial['state_name'] not in ('READY', 'READY_LEAVE') or not initial['origins_valid']:
                self.confirm_origin_software()
        elif initial['state_name'] == 'NEED_ORIGIN' or not initial['origins_valid']:
            self.wait_key()
        start_arm = self.real_tray_origin_health()
        self.record('stack_ready', state=start_arm['state_name'],
                    tray_count=start_arm['tray_count'],
                    place_z_cdeg=self.place_z_cdeg,
                    color_order=color_order,
                    start_pose_cdeg=[start_arm['z_cdeg'], start_arm['yaw_cdeg'], start_arm['reach_cdeg']])

        def _predict_at_pose(pixel, arm_pose):
            horiz = [arm_pose['yaw_cdeg'], arm_pose['reach_cdeg']]
            world = self.origin_model.predict_world(pixel, horizontal_cdeg=horiz)
            target = self.origin_model.predict_target(
                pixel,
                horizontal_cdeg=horiz,
                calibration=self.calibration,
                follow_controller=self.follow_controller,
                radial_offset_mm=self.radial_offset_mm,
                tangent_offset_mm=self.tangent_offset_mm,
                yaw_offset_deg=self.yaw_offset_deg,
            )
            return world, target

        csv_rows = []
        self.context = test_id, 0, work_id
        self.started = True
        self.command = 1
        try:
            # 1. 原点识别第 1 个目标颜色
            first_color = color_order[0]
            first_px, first_cand = self.stack_observer.observe_color(
                first_color, floor=self.clock(), health=self.real_tray_origin_health)
            start_arm = self.real_tray_origin_health()
            if self.clock() - self.stack_observer.acquired_at >= 0.8:
                raise RuntimeError('底层物料初始观测已过期')
            w0, t0 = _predict_at_pose(first_px, start_arm)
            obs_cache = {first_color: (first_px, first_cand, w0, t0, start_arm)}
            self.record('stack_target_confirmed', slot=1, color_id=first_color,
                        color_name=COLORS[first_color], work_id=work_id,
                        pose_cdeg=[start_arm['z_cdeg'], start_arm['yaw_cdeg'], start_arm['reach_cdeg']],
                        base_px=[round(float(first_px[0]), 2), round(float(first_px[1]), 2)],
                        base_radius_px=round(first_cand.base_radius_px, 2),
                        fit_residual_px=round(first_cand.fit_residual_px, 2),
                        world_mm=[round(float(w0[0]), 2), round(float(w0[1]), 2)],
                        target_cdeg=t0, place_z_cdeg=self.place_z_cdeg,
                        jitter_px=round(self.stack_observer.jitter_px, 2))
            if self.save_snapshot is not None and self.stack_observer.last_frame is not None:
                self.save_snapshot(1, first_color, first_px, first_cand, t0, self.stack_observer.last_frame)

            # 2. 进入暂存区独立测试流程 (work_id=104)
            self.client.arm_test_begin(test_id, work_id)
            ready_arm = self.wait_arm('WAIT_VISION', ('PREPARING',), timeout=20)
            tray_count = ready_arm.get('tray_count', 3)
            if tray_count < 3:
                raise RuntimeError(f'暂存区码垛要求托盘满载 3 块，当前 tray_count={tray_count}')

            # 3. 按第 3 组颜色顺序逐个码垛（slot = 1 -> 2 -> 3）
            for idx, color_id in enumerate(color_order):
                slot = idx + 1
                if idx > 0:
                    obs_pose = self.checked_arm()
                    self.sleep(0.15)
                    px, cand = self.stack_observer.observe_color(
                        color_id, floor=self.clock(), health=self.checked_arm)
                    obs_pose = self.checked_arm()
                    w, t = _predict_at_pose(px, obs_pose)
                    obs_cache[color_id] = (px, cand, w, t, obs_pose)
                    self.record('stack_target_confirmed', slot=slot, color_id=color_id,
                                color_name=COLORS[color_id], work_id=work_id,
                                pose_cdeg=[obs_pose['z_cdeg'], obs_pose['yaw_cdeg'], obs_pose['reach_cdeg']],
                                base_px=[round(float(px[0]), 2), round(float(px[1]), 2)],
                                base_radius_px=round(cand.base_radius_px, 2),
                                fit_residual_px=round(cand.fit_residual_px, 2),
                                world_mm=[round(float(w[0]), 2), round(float(w[1]), 2)],
                                target_cdeg=t, place_z_cdeg=self.place_z_cdeg,
                                jitter_px=round(self.stack_observer.jitter_px, 2))
                    if self.save_snapshot is not None and self.stack_observer.last_frame is not None:
                        self.save_snapshot(slot, color_id, px, cand, t, self.stack_observer.last_frame)

                px, cand, w, target, obs_pose = obs_cache[color_id]
                csv_rows.append(dict(
                    slot=slot, color_id=color_id, color_name=COLORS[color_id],
                    obs_z_cdeg=obs_pose['z_cdeg'], obs_yaw_cdeg=obs_pose['yaw_cdeg'],
                    obs_reach_cdeg=obs_pose['reach_cdeg'],
                    base_u_px=round(float(px[0]), 2), base_v_px=round(float(px[1]), 2),
                    base_radius_px=round(cand.base_radius_px, 2),
                    fit_residual_px=round(cand.fit_residual_px, 2),
                    world_x_mm=round(float(w[0]), 2), world_y_mm=round(float(w[1]), 2),
                    target_yaw_cdeg=target[1], target_reach_cdeg=target[2],
                    place_z_cdeg=self.place_z_cdeg,
                    target_yaw_deg=round(target[1] / 300.0, 3),
                    target_reach_mm=round(target[2] * 113.1 / 36000.0, 2),
                ))
                placed = self.place_to_ring(slot, target, tray_count)
                tray_count = placed.get('tray_count', tray_count - 1)
                self.results.append(dict(
                    slot=slot,
                    color_id=color_id,
                    color_name=COLORS[color_id],
                    base_px=[float(px[0]), float(px[1])],
                    place_target_cdeg=[self.place_z_cdeg, target[1], target[2]],
                    placed_tray_count=tray_count,
                    reobserved_before_place=(idx > 0),
                    physical_place_completed=True,
                ))
        finally:
            if csv_rows:
                csv_path = self._save_stack_csv(csv_rows)
                self.record('stack_csv_saved', path=str(csv_path), rows=len(csv_rows))

        self.command += 1
        self.client.arm_finish(*self.context, self.command)
        final_arm = self.wait_arm('READY_LEAVE', ('PARKING',), timeout=40)
        if final_arm.get('tray_count') != 0:
            raise RuntimeError(f'码垛结束时托盘计数异常：期望 0，实际 {final_arm.get("tray_count")}')
        result = dict(
            mode='real_tray_stacking',
            work_id=work_id,
            color_order=color_order,
            positions=self.results,
            origin_model_used=True,
            place_z_cdeg=self.place_z_cdeg,
            physical_place_completed=True,
            final_arm=final_arm,
        )
        self.record('stack_sequence_completed', **result)
        return result

    def run_station(self, status, color_order):
        """整车路线模式：在 STM32 自动切入 WAIT_VISION (work_id=107) 后，逐色识别底层物料并码垛。"""
        work_id = int(status['work_id'])
        if work_id != 107:
            raise ValueError(f'整车第二轮码垛仅支持 work_id=107，当前 {work_id}')
        color_order = [int(c) for c in color_order]
        if len(color_order) != 3 or len(set(color_order)) != 3:
            raise ValueError(f'码垛颜色顺序须包含 3 个互不相同的颜色，当前 {color_order}')
        self.context = (int(status['route_id']), int(status['point_index']), work_id)
        self.command = 0
        self.results = []
        self.started = True
        ready_arm = self.wait_arm('WAIT_VISION', ('PREPARING',), timeout=20)
        if not ready_arm.get('tray_enabled') or ready_arm.get('tray_uncertain'):
            raise RuntimeError(f'电控托盘未启用或状态不确定: {ready_arm}')
        tray_count = ready_arm.get('tray_count')
        if tray_count != 3:
            raise RuntimeError(f'暂存区码垛要求托盘满载 3 块，当前 tray_count={tray_count}')

        def _predict_at_pose(pixel, arm_pose):
            horiz = [arm_pose['yaw_cdeg'], arm_pose['reach_cdeg']]
            world = self.origin_model.predict_world(pixel, horizontal_cdeg=horiz)
            target = self.origin_model.predict_target(
                pixel,
                horizontal_cdeg=horiz,
                calibration=self.calibration,
                follow_controller=self.follow_controller,
                radial_offset_mm=self.radial_offset_mm,
                tangent_offset_mm=self.tangent_offset_mm,
                yaw_offset_deg=self.yaw_offset_deg,
            )
            return world, target

        csv_rows = []
        try:
            batch_cache = None
            if self.batch_observe_all:
                batch_found = self.stack_observer.observe_colors_batch(
                    color_order,
                    floor=self.clock(),
                    health=self.checked_arm,
                    allow_centroid_after_s=self.allow_centroid_after_s,
                )
                obs_pose = self.checked_arm()
                batch_cache = {}
                for idx, color_id in enumerate(color_order):
                    slot = idx + 1
                    px, cand, jitter_px = batch_found[color_id]
                    w, target = _predict_at_pose(px, obs_pose)
                    batch_cache[color_id] = (px, cand, w, target, obs_pose, jitter_px)
                    self.record('stack_target_confirmed', slot=slot, color_id=color_id,
                                color_name=COLORS[color_id], work_id=work_id,
                                batch_observed=True,
                                pose_cdeg=[obs_pose['z_cdeg'], obs_pose['yaw_cdeg'], obs_pose['reach_cdeg']],
                                base_px=[round(float(px[0]), 2), round(float(px[1]), 2)],
                                base_radius_px=round(cand.base_radius_px, 2),
                                fit_residual_px=round(cand.fit_residual_px, 2),
                                world_mm=[round(float(w[0]), 2), round(float(w[1]), 2)],
                                target_cdeg=target, place_z_cdeg=self.place_z_cdeg,
                                jitter_px=round(jitter_px, 2))
                    if self.save_snapshot is not None and self.stack_observer.last_frame is not None:
                        self.save_snapshot(slot, color_id, px, cand, target, self.stack_observer.last_frame)

            for idx, color_id in enumerate(color_order):
                slot = idx + 1
                if batch_cache is not None:
                    px, cand, w, target, obs_pose, _ = batch_cache[color_id]
                    reobserved = False
                else:
                    floor = self.clock() + (0.15 if idx > 0 else 0.0)
                    px, cand = self.stack_observer.observe_color(
                        color_id, floor=floor, health=self.checked_arm,
                        allow_centroid_after_s=self.allow_centroid_after_s,
                    )
                    obs_pose = self.checked_arm()
                    w, target = _predict_at_pose(px, obs_pose)
                    reobserved = (idx > 0)
                    self.record('stack_target_confirmed', slot=slot, color_id=color_id,
                                color_name=COLORS[color_id], work_id=work_id,
                                pose_cdeg=[obs_pose['z_cdeg'], obs_pose['yaw_cdeg'], obs_pose['reach_cdeg']],
                                base_px=[round(float(px[0]), 2), round(float(px[1]), 2)],
                                base_radius_px=round(cand.base_radius_px, 2),
                                fit_residual_px=round(cand.fit_residual_px, 2),
                                world_mm=[round(float(w[0]), 2), round(float(w[1]), 2)],
                                target_cdeg=target, place_z_cdeg=self.place_z_cdeg,
                                jitter_px=round(self.stack_observer.jitter_px, 2))
                    if self.save_snapshot is not None and self.stack_observer.last_frame is not None:
                        self.save_snapshot(slot, color_id, px, cand, target, self.stack_observer.last_frame)
                csv_rows.append(dict(
                    slot=slot, color_id=color_id, color_name=COLORS[color_id],
                    obs_z_cdeg=obs_pose['z_cdeg'], obs_yaw_cdeg=obs_pose['yaw_cdeg'],
                    obs_reach_cdeg=obs_pose['reach_cdeg'],
                    base_u_px=round(float(px[0]), 2), base_v_px=round(float(px[1]), 2),
                    base_radius_px=round(cand.base_radius_px, 2),
                    fit_residual_px=round(cand.fit_residual_px, 2),
                    world_x_mm=round(float(w[0]), 2), world_y_mm=round(float(w[1]), 2),
                    target_yaw_cdeg=target[1], target_reach_cdeg=target[2],
                    place_z_cdeg=self.place_z_cdeg,
                    target_yaw_deg=round(target[1] / 300.0, 3),
                    target_reach_mm=round(target[2] * 113.1 / 36000.0, 2),
                ))
                placed = self.place_to_ring(slot, target, tray_count)
                tray_count = placed.get('tray_count', tray_count - 1)
                self.results.append(dict(
                    slot=slot,
                    color_id=color_id,
                    color_name=COLORS[color_id],
                    base_px=[float(px[0]), float(px[1])],
                    place_target_cdeg=[self.place_z_cdeg, target[1], target[2]],
                    placed_tray_count=tray_count,
                    reobserved_before_place=reobserved,
                    physical_place_completed=True,
                ))
        finally:
            if csv_rows:
                csv_path = self._save_stack_csv(csv_rows)
                self.record('stack_csv_saved', path=str(csv_path), rows=len(csv_rows))

        self.command += 1
        self.client.arm_finish(*self.context, self.command)
        final_arm = self.wait_arm('READY_LEAVE', ('PARKING',), timeout=40)
        if final_arm.get('tray_count') != 0:
            raise RuntimeError(f'码垛结束时托盘计数异常：期望 0，实际 {final_arm.get("tray_count")}')
        result = dict(
            mode='full_competition_work',
            station='storage_stacking',
            route_id=self.context[0],
            point_index=self.context[1],
            work_id=work_id,
            color_order=color_order,
            positions=list(self.results),
            place_z_cdeg=self.place_z_cdeg,
            arm_parked=True,
            physical_place_completed=True,
            physical_grasp_completed=False,
            final_arm=final_arm,
        )
        self.record('stack_station_completed', **result)
        return result


def _draw_stack_snapshot(path, slot, color_id, px, cand, target, frame):
    img = frame.copy()
    cx, cy = int(round(float(px[0]))), int(round(float(px[1])))
    cv2.circle(img, (cx, cy), int(round(cand.base_radius_px)), (0, 0, 255), 2)
    cv2.drawMarker(img, (cx, cy), (0, 255, 0), cv2.MARKER_CROSS, 18, 2)
    label = f'S{slot} C{color_id}({COLORS[color_id]}) ({cx},{cy}) y={target[1]/300:.2f} r={target[2]*113.1/36000:.2f}mm'
    cv2.putText(img, label, (max(5, cx - 110), max(25, cy - 18)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
    cv2.imwrite(str(path), img)


class _CameraFrameSource:
    """后台轻量采帧器，供 StackObserver 读取最新相机帧与时间戳。"""

    def __init__(self, config):
        self._camera = Camera(config)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._seq = 0
        self._latest = None

    def start(self):
        self._camera.open()
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self):
        while not self._stop.is_set():
            ok, frame, _ = self._camera.read()
            if not ok or frame is None:
                time.sleep(0.01)
                continue
            now = time.monotonic()
            with self._lock:
                self._seq += 1
                self._latest = (self._seq, now, frame)

    def latest(self):
        with self._lock:
            return self._latest

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        self._camera.release()


def run_live(args, color_order, config, calibration, origin_model, hsv_profile):
    detector = StackBaseDetector(profile=hsv_profile)
    lock_path = Path(tempfile.gettempdir()) / f'robot-preview-start-{os.getuid()}.lock'
    with lock_path.open('a') as lock, ExitStack() as restore:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if not args.vision_only:
            status = subprocess.run(['systemctl', '--user', 'is-active', 'competition-button.service'],
                                    capture_output=True, text=True)
            if status.stdout.strip() not in ('inactive', 'failed'):
                raise RuntimeError('正式比赛按键服务仍在占用，请停车后退出正式模式')
        if args.take_devices:
            services = ('material-vision.service',) if args.vision_only else ('chassis-button.service', 'material-vision.service')
            for service in services:
                if subprocess.run(['systemctl', '--user', 'is-active', '--quiet', service],
                                  check=False).returncode == 0:
                    restore.callback(subprocess.run, ['systemctl', '--user', 'start', service], check=True)
                    subprocess.run(['systemctl', '--user', 'stop', service], check=True)
        if args.vision_only:
            ensure_camera_free(config.source)
        source = _CameraFrameSource(config)
        source.start()
        try:
            observer = StackObserver(source, detector, confirm_frames=3, confirm_span_s=0.15)
            if args.vision_only:
                found = {}
                for idx, color_id in enumerate(color_order, start=1):
                    px, cand = observer.observe_color(color_id, floor=time.monotonic())
                    target = origin_model.predict_target(px) if origin_model is not None else None
                    found[str(color_id)] = dict(
                        slot=idx, color_name=COLORS[color_id],
                        base_px=[round(float(px[0]), 2), round(float(px[1]), 2)],
                        base_radius_px=round(cand.base_radius_px, 2),
                        fit_residual_px=round(cand.fit_residual_px, 2),
                        target_cdeg=target,
                    )
                    if observer.last_frame is not None and target is not None:
                        _draw_stack_snapshot(
                            args.output / f'stack_{idx}_color{color_id}_vision.jpg',
                            idx, color_id, px, cand, target, observer.last_frame,
                        )
                return dict(mode='vision_only_stack', color_order=color_order, detected=found, motion_sent=False)

            import serial
            from pi_vision.electrical_link import ElectricalClient
            with serial.Serial(args.port, 115200, timeout=.02, write_timeout=1, exclusive=True) as port:
                client = ElectricalClient(port)

                def save_snap(slot, color_id, px, cand, target, frame):
                    _draw_stack_snapshot(
                        args.output / f'stack_{slot}_color{color_id}_detected.jpg',
                        slot, color_id, px, cand, target, frame,
                    )

                trial = StackTrial(
                    client, args.output, calibration, observer, origin_model,
                    work_id=args.work_id,
                    assume_origin=args.assume_origin,
                    place_z_cdeg=args.place_z_cdeg,
                    radial_offset_mm=args.radial_offset_mm,
                    tangent_offset_mm=args.tangent_offset_mm,
                    yaw_offset_deg=args.yaw_offset_deg,
                    save_snapshot=save_snap,
                )
                try:
                    return trial.run_stack(color_order, int(time.time()))
                except BaseException as exc:
                    trial.record('failed', reason=str(exc), completed_positions=trial.results)
                    if trial.started and isinstance(exc, KeyboardInterrupt):
                        try:
                            trial.client.stop(0)
                        except Exception as stop_error:
                            trial.record('stop_unconfirmed', reason=str(stop_error))
                    raise
        finally:
            source.stop()


def main(argv=None):
    parser = argparse.ArgumentParser(description='暂存区第二轮同色物料码垛试验工具（支持 6 色）')
    parser.add_argument('--colors', help='第二轮 3 位颜色顺序（1红 2黄 3蓝 4绿 5黑 6浅蓝），例如 321 或 516')
    parser.add_argument('--task-code', help='完整四组任务码（自动取第 3 组），例如 156+123+516+231')
    parser.add_argument('--camera-config', type=Path, help='物料相机 YAML 配置文件')
    parser.add_argument('--calibration', type=Path, help='放置区地面标定 JSON 文件')
    parser.add_argument('--origin-model', type=Path, help='原点一步到位预测模型 JSON（如 config/arm_ring_origin_model.json）')
    parser.add_argument('--hsv-profile', type=Path, help='可选：6 色 HSV 标定配置文件 YAML')
    parser.add_argument('--port', help='电控串口路径')
    parser.add_argument('--output', type=Path, help='输出日志目录')
    parser.add_argument('--image', type=Path, help='离线回放单张图片，不连接相机或电控')
    parser.add_argument('--vision-only', action='store_true', help='仅连接相机识别 3 个目标颜色，不发运动指令')
    parser.add_argument('--check-calibration', action='store_true', help='仅检查相机、标定、原点模型与 HSV 配置')
    parser.add_argument('--take-devices', action='store_true', help='运行期间临时接管视觉/底盘服务设备')
    parser.add_argument('--assume-origin', action='store_true', help='免按 KEY，默认当前在原点并自动软件确认原点')
    parser.add_argument('--work-id', type=int, choices=(104, 107), default=104,
                        help='暂存区工位号（独立测试默认 104 以触发电控自动初始化 tray_count=3；整车联调可切 107）')
    parser.add_argument('--place-z-cdeg', type=int, default=DEFAULT_STACK_Z_CDEG,
                        help=f'码垛放置 Z 绝对角度（默认 {DEFAULT_STACK_Z_CDEG}，即 -85 mm）')
    parser.add_argument('--radial-offset-mm', type=float, default=0.0, help='径向微调偏置 (mm)')
    parser.add_argument('--tangent-offset-mm', type=float, default=0.0, help='切向微调偏置 (mm)')
    parser.add_argument('--yaw-offset-deg', type=float, default=0.0, help='偏航微调偏置 (deg)')
    args = parser.parse_args(argv)

    try:
        hsv_profile = load_profile(args.hsv_profile) if args.hsv_profile else validate_profile(None)
        config = load_config(args.camera_config).camera if args.camera_config else None
        calibration = (load_floor_calibration(args.calibration, config, lower=False)
                       if args.calibration else None)
        origin_model = (load_origin_model(args.origin_model, camera=config)
                        if args.origin_model else None)
        if args.check_calibration:
            if not (args.camera_config and args.calibration and args.origin_model):
                raise ValueError('--check-calibration 须同时指定 --camera-config、--calibration 和 --origin-model')
            if args.place_z_cdeg >= 0 or args.place_z_cdeg < ARM_Z_MIN_CDEG:
                raise ValueError(f'--place-z-cdeg 超出允许范围 [{ARM_Z_MIN_CDEG}, 0)')
            print('暂存区码垛标定、原点预测模型及 6 色 HSV 配置检查通过')
            return
        color_order = parse_stack_colors(args.colors, args.task_code)
        if args.image:
            frame = cv2.imread(str(args.image))
            if frame is None:
                raise ValueError(f'无法读取回放图片: {args.image}')
            detector = StackBaseDetector(profile=hsv_profile)
            detected = {}
            for idx, cid in enumerate(color_order, start=1):
                cands = detector.detect(frame, requested_color=cid)
                items = []
                for c in cands:
                    item = asdict(c)
                    if origin_model is not None:
                        item['target_cdeg'] = origin_model.predict_target((c.center_x, c.center_y))
                    items.append(item)
                detected[str(cid)] = items
            result = dict(mode='image_replay_stack', color_order=color_order, detected=detected, motion_sent=False)
            if args.output is not None:
                args.output.mkdir(parents=True, exist_ok=True)
                (args.output / 'result.json').write_text(json.dumps(result, indent=2, ensure_ascii=False))
            print(json.dumps(result, indent=2, ensure_ascii=False))
            return
        if args.output is None:
            raise ValueError('须指定 --output 日志目录')
        if not args.vision_only and (not args.port or not args.calibration or not args.origin_model):
            raise ValueError('实机码垛须指定 --port、--calibration 和 --origin-model')
    except (ValueError, OSError) as exc:
        parser.error(str(exc))

    args.output.mkdir(parents=True, exist_ok=False)
    result = run_live(args, color_order, config, calibration, origin_model, hsv_profile)
    (args.output / 'result.json').write_text(json.dumps(result, indent=2, ensure_ascii=False))
    print(json.dumps(result, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
