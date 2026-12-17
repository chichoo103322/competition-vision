"""Fit, validate, export, and replay one-shot origin placement predictions from saved ring labels."""

import argparse
import json
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from tools.arm_ring_trial import DEFAULT_PLACE_Z_CDEG, FloorCalibration, REACH_MM_PER_CDEG
from tools.arm_three_color_trial import ARRIVAL_TOLERANCES


RINGS = (1, 2, 3)
REFERENCE_PIXEL = [648, 359]
NOMINAL_RADIUS_MM = 230.0
ORIGIN_Z_TOLERANCE_CDEG = 135
ORIGIN_HORIZONTAL_TOLERANCE_CDEG = 180


def forward_kinematics(yaw_deg, reach_mm, r0_mm, y_lat_mm=0.0):
    angle = math.radians(float(yaw_deg))
    radius = float(r0_mm) + float(reach_mm)
    y_lat = float(y_lat_mm)
    return np.array([
        radius * math.cos(angle) - y_lat * math.sin(angle),
        radius * math.sin(angle) + y_lat * math.cos(angle),
    ], dtype=float)


def inverse_kinematics(world_x, world_y, r0_mm, y_lat_mm=0.0):
    rho = math.hypot(float(world_x), float(world_y))
    y_lat = float(y_lat_mm)
    radius = math.sqrt(max(rho * rho - y_lat * y_lat, 1e-12))
    angle = math.atan2(float(world_y), float(world_x)) - math.atan2(y_lat, radius)
    return math.degrees(angle), radius - float(r0_mm)


def captures_from_recordings(directory):
    captures = []
    for path in sorted(Path(directory).glob('*/events.jsonl')):
        capture = dict(
            run=path.parent.name,
            origin=None,
            origins_by_ring={},
            predictions={},
            results=[],
            low_checks=[],
        )
        with path.open() as log:
            for line in log:
                try:
                    event = json.loads(line)
                except json.JSONDecodeError as exc:
                    if not line.endswith('\n'):
                        break  # Power loss can leave a partial final line.
                    raise ValueError(f'打标日志无法解析 {path}') from exc
                kind = event.get('event')
                if kind == 'ring_label_origin':
                    origin = event['arm_cdeg']
                    if capture['origin'] is None:
                        capture['origin'] = origin
                    capture['predictions'].update(event['predictions'])
                    for ring in event['predictions']:
                        capture['origins_by_ring'][ring] = origin
                elif kind == 'ring_label_result' and event.get('status') == 'placement_reference_aligned':
                    final = event['placement_iterations'][-1]
                    capture['results'].append(dict(
                        ring=event['position'], pose=event['placement_center_pose_cdeg'],
                        delta=event['origin_prediction_delta_mm'], target=event['prediction']['target_cdeg'],
                        error=final['error_norm_px'], span=final['max_center_span_px'],
                        reference=event['placement_reference_px'],
                    ))
                elif kind == 'ring_placement_reference_check':
                    frames = event.get('placement_frames') or []
                    arm_cdeg = frames[-1].get('arm_cdeg') if frames else None
                    if arm_cdeg is not None and 'error_px' in event and 'error_norm_px' in event:
                        capture['low_checks'].append(dict(
                            ring=int(event['position']),
                            attempt=int(event.get('attempt', 0)),
                            pose=[float(v) for v in arm_cdeg],
                            error_vec=[float(v) for v in event['error_px']],
                            error=float(event['error_norm_px']),
                            span=float(event.get('max_center_span_px', 0.0)),
                            reference=list(REFERENCE_PIXEL),
                        ))
        if capture['origin'] is not None:
            captures.append(capture)
    return captures


def origin_for(capture, ring):
    origin = capture.get('origins_by_ring', {}).get(str(ring), capture['origin'])
    if origin is None or len(origin) != 3 or any(abs(value) > limit for value, limit in zip(
            origin, (ORIGIN_Z_TOLERANCE_CDEG, *ARRIVAL_TOLERANCES[1:]), strict=True)):
        raise ValueError('预测模型要求在标定拍照原点采集')
    return origin


def _pose_to_physical(pose_cdeg):
    return float(pose_cdeg[1]) / 300.0, float(pose_cdeg[2]) * REACH_MM_PER_CDEG


def _low_checks_for_capture(capture):
    if 'low_checks' in capture:
        return capture['low_checks']
    # Support 坐标配对.json style records if passed directly.
    checks = []
    for sample in capture.get('low_samples', []):
        pose = sample.get('encoder_pose_cdeg')
        err_vec = sample.get('error_vector_px')
        if pose is not None and err_vec is not None:
            checks.append(dict(
                ring=int(sample['ring']),
                attempt=int(sample.get('attempt', 0)),
                pose=[float(v) for v in pose],
                error_vec=[float(v) for v in err_vec],
                error=float(sample['error_px']),
                span=float(sample['frame_spread_px']),
                reference=list(REFERENCE_PIXEL),
            ))
    return checks


def fit_low_height_jacobian(captures, *, max_spread_px=2.5, exclude_run=None):
    rows = []
    targets = []
    for capture in captures:
        run_id = capture.get('run') or capture.get('run_id')
        if exclude_run is not None and run_id == exclude_run:
            continue
        by_ring = {}
        for check in _low_checks_for_capture(capture):
            if (check['span'] <= max_spread_px
                    and abs(check['pose'][0] - DEFAULT_PLACE_Z_CDEG) <= 180):
                by_ring.setdefault(int(check['ring']), []).append(check)
        for checks in by_ring.values():
            if len(checks) < 2:
                continue
            checks.sort(key=lambda item: item['attempt'])
            base = checks[-1]
            yaw_b, reach_b = _pose_to_physical(base['pose'])
            world_b = forward_kinematics(yaw_b, reach_b, NOMINAL_RADIUS_MM)
            ex_b, ey_b = base['error_vec']
            for item in checks[:-1]:
                yaw_s, reach_s = _pose_to_physical(item['pose'])
                world_s = forward_kinematics(yaw_s, reach_s, NOMINAL_RADIUS_MM)
                dwx, dwy = world_b - world_s
                ang = math.radians(yaw_s)
                d_rad = dwx * math.cos(ang) + dwy * math.sin(ang)
                d_tan = -dwx * math.sin(ang) + dwy * math.cos(ang)
                rows.append([item['error_vec'][0] - ex_b, item['error_vec'][1] - ey_b])
                targets.append([d_rad, d_tan])
    if len(rows) < 2:
        return None
    matrix, *_ = np.linalg.lstsq(np.asarray(rows, dtype=float), np.asarray(targets, dtype=float), rcond=None)
    return matrix


def extract_training_samples(captures, *, jacobian=None, max_spread_px=2.5, include_jacobian_refined=True):
    samples = []
    seen = set()
    for capture in captures:
        run_id = capture.get('run') or capture.get('run_id')
        predictions = capture.get('predictions') or capture.get('high_view_predictions') or {}
        # 1. Strictly accepted low-height aligned results
        for label in capture.get('results', []):
            ring = int(label['ring'])
            if (label.get('reference') != REFERENCE_PIXEL or not 0 <= label['error'] <= 4
                    or not 0 <= label['span'] <= 4 or abs(label['pose'][0] - DEFAULT_PLACE_Z_CDEG) > 180):
                continue
            observed = predictions.get(str(ring), {})
            if observed.get('forward_clamped') or 'pixel' not in observed:
                continue
            try:
                origin_for(capture, ring)
            except ValueError:
                continue
            yaw_deg, reach_mm = _pose_to_physical(label['pose'])
            samples.append(dict(
                run=run_id, ring=ring, accepted=True,
                pixel=[float(observed['pixel'][0]), float(observed['pixel'][1])],
                yaw_deg=yaw_deg, reach_mm=reach_mm,
                low_error_px=float(label['error']),
            ))
            seen.add((run_id, ring))

        if not include_jacobian_refined or jacobian is None:
            continue

        # 2. Additional clean low-height captures refined to center via local low-height Jacobian
        by_ring = {}
        for check in _low_checks_for_capture(capture):
            ring = int(check['ring'])
            if (run_id, ring) in seen:
                continue
            if (check['span'] <= max_spread_px
                    and abs(check['pose'][0] - DEFAULT_PLACE_Z_CDEG) <= 180):
                by_ring.setdefault(ring, []).append(check)
        for ring, checks in by_ring.items():
            observed = predictions.get(str(ring), {})
            if observed.get('forward_clamped') or 'pixel' not in observed:
                continue
            try:
                origin_for(capture, ring)
            except ValueError:
                continue
            best = min(checks, key=lambda item: item['error'])
            yaw_deg, reach_mm = _pose_to_physical(best['pose'])
            d_rad, d_tan = np.asarray(best['error_vec'], dtype=float) @ jacobian
            ang = math.radians(yaw_deg)
            world = forward_kinematics(yaw_deg, reach_mm, NOMINAL_RADIUS_MM)
            wx = world[0] + d_rad * math.cos(ang) - d_tan * math.sin(ang)
            wy = world[1] + d_rad * math.sin(ang) + d_tan * math.cos(ang)
            corr_yaw, corr_reach = inverse_kinematics(wx, wy, NOMINAL_RADIUS_MM)
            samples.append(dict(
                run=run_id, ring=ring, accepted=False,
                pixel=[float(observed['pixel'][0]), float(observed['pixel'][1])],
                yaw_deg=corr_yaw, reach_mm=corr_reach,
                low_error_px=float(best['error']),
            ))
            seen.add((run_id, ring))
    return samples


def _solve_similarity(samples, r0_mm, y_lat_mm, *, camera_matrix=None, dist_coeffs=None):
    count = len(samples)
    design = np.zeros((2 * count, 4), dtype=float)
    rhs = np.zeros(2 * count, dtype=float)
    for idx, sample in enumerate(samples):
        u, v = float(sample['pixel'][0]), float(sample['pixel'][1])
        if camera_matrix is not None and dist_coeffs is not None:
            u, v = _undistort_with_intrinsics(u, v, camera_matrix, dist_coeffs)
        wx, wy = forward_kinematics(sample['yaw_deg'], sample['reach_mm'], r0_mm, y_lat_mm)
        design[2 * idx] = [u, -v, 1.0, 0.0]
        rhs[2 * idx] = wx
        design[2 * idx + 1] = [v, u, 0.0, 1.0]
        rhs[2 * idx + 1] = wy
    weights, *_ = np.linalg.lstsq(design, rhs, rcond=None)
    residual = design @ weights - rhs
    return weights, float(np.dot(residual, residual))


def _solve_affine(samples, r0_mm, y_lat_mm, *, camera_matrix=None, dist_coeffs=None):
    count = len(samples)
    design = np.zeros((count, 3), dtype=float)
    rhs = np.zeros((count, 2), dtype=float)
    for idx, sample in enumerate(samples):
        u, v = float(sample['pixel'][0]), float(sample['pixel'][1])
        if camera_matrix is not None and dist_coeffs is not None:
            u, v = _undistort_with_intrinsics(u, v, camera_matrix, dist_coeffs)
        wx, wy = forward_kinematics(sample['yaw_deg'], sample['reach_mm'], r0_mm, y_lat_mm)
        design[idx] = [u, v, 1.0]
        rhs[idx] = [wx, wy]
    matrix, *_ = np.linalg.lstsq(design, rhs, rcond=None)  # shape (3, 2)
    residual = design @ matrix - rhs
    return matrix, float(np.sum(residual * residual))


def _undistort_with_intrinsics(u, v, camera_matrix, dist_coeffs):
    import cv2
    pt = np.array([[[float(u), float(v)]]], dtype=np.float64)
    out = cv2.undistortPoints(pt, camera_matrix, dist_coeffs, P=camera_matrix)
    return float(out[0, 0, 0]), float(out[0, 0, 1])


def _solve_homography(samples, r0_mm, y_lat_mm, *, camera_matrix=None, dist_coeffs=None):
    import cv2
    src = []
    dst = []
    for sample in samples:
        u, v = float(sample['pixel'][0]), float(sample['pixel'][1])
        if camera_matrix is not None and dist_coeffs is not None:
            u, v = _undistort_with_intrinsics(u, v, camera_matrix, dist_coeffs)
        wx, wy = forward_kinematics(sample['yaw_deg'], sample['reach_mm'], r0_mm, y_lat_mm)
        src.append([u, v])
        dst.append([wx, wy])
    src_arr = np.asarray(src, dtype=np.float64)
    dst_arr = np.asarray(dst, dtype=np.float64)
    H, _ = cv2.findHomography(src_arr, dst_arr, method=0)
    if H is None or H.shape != (3, 3) or not np.isfinite(H).all() or abs(H[2, 2]) < 1e-12:
        return None, float('inf')
    H = H / H[2, 2]
    proj = np.c_[src_arr, np.ones(len(src_arr))] @ H.T
    if np.any(np.abs(proj[:, 2]) < 1e-8):
        return None, float('inf')
    pred = proj[:, :2] / proj[:, 2:3]
    diff = pred - dst_arr
    return H, float(np.sum(diff * diff))


class OriginPlacementModel:
    """Kinematic similarity/affine/homography model mapping origin Z=0 ring pixels directly to 142 mm placement pose."""

    model_type = 'kinematic_similarity'
    SUPPORTED_TYPES = ('kinematic_similarity', 'kinematic_affine', 'kinematic_homography')

    def __init__(self, *, r0_mm, y_lat_mm, tx_mm=0.0, ty_mm=0.0,
                 sim_a=None, sim_b=None,
                 aff_xu=None, aff_xv=None, aff_yu=None, aff_yv=None,
                 homography=None,
                 radial_k1=0.0,
                 camera_matrix=None, dist_coeffs=None,
                 model_type=None,
                 camera_source=None, resolution=None, camera_flip=0, camera_undistort=False,
                 photo_z_cdeg=0, place_z_cdeg=DEFAULT_PLACE_Z_CDEG,
                 reference_pixel=None, metadata=None):
        self.r0_mm = float(r0_mm)
        self.y_lat_mm = float(y_lat_mm)
        self.radial_k1 = float(radial_k1)
        self.camera_source = camera_source
        self.resolution = None if resolution is None else [int(resolution[0]), int(resolution[1])]
        self.camera_flip = int(camera_flip)
        self.camera_undistort = bool(camera_undistort)
        self.photo_z_cdeg = int(photo_z_cdeg)
        self.place_z_cdeg = int(place_z_cdeg)
        self.reference_pixel = list(REFERENCE_PIXEL if reference_pixel is None else reference_pixel)
        self.metadata = dict(metadata or {})

        if (camera_matrix is None) != (dist_coeffs is None):
            raise ValueError('camera_matrix 与 dist_coeffs 必须同时提供')
        if camera_matrix is not None:
            K = np.asarray(camera_matrix, dtype=np.float64)
            D = np.asarray(dist_coeffs, dtype=np.float64).reshape(-1)
            if K.shape != (3, 3) or not np.isfinite(K).all() or K[0, 0] <= 0 or K[1, 1] <= 0:
                raise ValueError('camera_matrix 须为有效的 3x3 相机内参矩阵')
            if D.size < 4 or not np.isfinite(D).all():
                raise ValueError('dist_coeffs 须包含至少 4 个有效畸变系数')
            self.camera_matrix = K
            self.dist_coeffs = D
        else:
            self.camera_matrix = None
            self.dist_coeffs = None

        has_affine = all(v is not None for v in (aff_xu, aff_xv, aff_yu, aff_yv))
        if model_type is None:
            if homography is not None:
                model_type = 'kinematic_homography'
            elif has_affine:
                model_type = 'kinematic_affine'
            else:
                model_type = 'kinematic_similarity'
        if model_type not in self.SUPPORTED_TYPES:
            raise ValueError(f'不支持的原点预测模型类型: {model_type}')
        self.model_type = model_type
        self.homography = None

        if self.model_type == 'kinematic_homography':
            if homography is None:
                raise ValueError('kinematic_homography 模型缺少 3x3 homography 矩阵')
            H = np.asarray(homography, dtype=np.float64)
            if H.shape != (3, 3) or not np.isfinite(H).all() or abs(H[2, 2]) < 1e-12:
                raise ValueError('homography 须为有效的 3x3 透视变换矩阵')
            self.homography = H / H[2, 2]
            cx = float(self.resolution[0]) * 0.5 if self.resolution else 640.0
            cy = float(self.resolution[1]) * 0.5 if self.resolution else 360.0
            p0 = self.homography @ np.array([cx, cy, 1.0])
            pu = self.homography @ np.array([cx + 1.0, cy, 1.0])
            pv = self.homography @ np.array([cx, cy + 1.0, 1.0])
            if min(abs(p0[2]), abs(pu[2]), abs(pv[2])) < 1e-8:
                raise ValueError('homography 在图像中心处奇异')
            w0 = p0[:2] / p0[2]
            du_w = pu[:2] / pu[2] - w0
            dv_w = pv[:2] / pv[2] - w0
            self.aff_xu, self.aff_yu = float(du_w[0]), float(du_w[1])
            self.aff_xv, self.aff_yv = float(dv_w[0]), float(dv_w[1])
            self.sim_a = 0.5 * (self.aff_xu + self.aff_yv)
            self.sim_b = 0.5 * (self.aff_yu - self.aff_xv)
            self.tx_mm = float(self.homography[0, 2]) if tx_mm == 0.0 else float(tx_mm)
            self.ty_mm = float(self.homography[1, 2]) if ty_mm == 0.0 else float(ty_mm)
        elif self.model_type == 'kinematic_affine':
            if not has_affine:
                raise ValueError('kinematic_affine 模型缺少 aff_xu/aff_xv/aff_yu/aff_yv 参数')
            self.aff_xu = float(aff_xu)
            self.aff_xv = float(aff_xv)
            self.aff_yu = float(aff_yu)
            self.aff_yv = float(aff_yv)
            self.sim_a = 0.5 * (self.aff_xu + self.aff_yv)
            self.sim_b = 0.5 * (self.aff_yu - self.aff_xv)
            self.tx_mm = float(tx_mm)
            self.ty_mm = float(ty_mm)
        else:
            if sim_a is None or sim_b is None:
                raise ValueError('kinematic_similarity 模型缺少 sim_a/sim_b 参数')
            self.sim_a = float(sim_a)
            self.sim_b = float(sim_b)
            self.aff_xu = self.sim_a
            self.aff_xv = -self.sim_b
            self.aff_yu = self.sim_b
            self.aff_yv = self.sim_a
            self.tx_mm = float(tx_mm)
            self.ty_mm = float(ty_mm)
        params = (self.r0_mm, self.y_lat_mm, self.aff_xu, self.aff_xv, self.aff_yu, self.aff_yv,
                  self.tx_mm, self.ty_mm, self.radial_k1)
        if not all(math.isfinite(v) for v in params):
            raise ValueError('原点预测模型参数包含无效数值')
        if not (150.0 <= self.r0_mm <= 380.0 and -60.0 <= self.y_lat_mm <= 60.0):
            raise ValueError(f'原点预测模型运动学参数越界 (r0={self.r0_mm}, y_lat={self.y_lat_mm})')
        if not (-0.6 <= self.radial_k1 <= 0.6):
            raise ValueError(f'原点预测模型径向畸变参数越界 (radial_k1={self.radial_k1})')
        scale_u = math.hypot(self.aff_xu, self.aff_yu)
        scale_v = math.hypot(self.aff_xv, self.aff_yv)
        if not (0.05 <= scale_u <= 2.0 and 0.05 <= scale_v <= 2.0):
            raise ValueError(f'原点预测模型像素比例异常 (scale_u={scale_u:.4f}, scale_v={scale_v:.4f})')

    @classmethod
    def fit(cls, samples, *, floor_config=None, camera_matrix=None, dist_coeffs=None, metadata=None):
        if len(samples) < 4:
            raise ValueError(f'至少需要 4 个打标样本以拟合原点预测模型，当前 {len(samples)}')
        K = None if camera_matrix is None else np.asarray(camera_matrix, dtype=np.float64)
        D = None if dist_coeffs is None else np.asarray(dist_coeffs, dtype=np.float64).reshape(-1)
        # Pure-numpy coarse-to-fine grid search over (r0_mm, y_lat_mm) with closed-form similarity solve.
        best_r0, best_ylat, best_loss = 255.0, -10.0, float('inf')
        for r0 in np.linspace(200.0, 310.0, 23):
            for y_lat in np.linspace(-35.0, 35.0, 15):
                _, loss = _solve_similarity(samples, float(r0), float(y_lat), camera_matrix=K, dist_coeffs=D)
                if loss < best_loss:
                    best_r0, best_ylat, best_loss = float(r0), float(y_lat), loss
        step_r0, step_ylat = 5.0, 5.0
        for _ in range(5):
            r0_grid = np.linspace(max(180.0, best_r0 - 2 * step_r0), min(320.0, best_r0 + 2 * step_r0), 9)
            yl_grid = np.linspace(max(-40.0, best_ylat - 2 * step_ylat), min(40.0, best_ylat + 2 * step_ylat), 9)
            for r0 in r0_grid:
                for y_lat in yl_grid:
                    _, loss = _solve_similarity(samples, float(r0), float(y_lat), camera_matrix=K, dist_coeffs=D)
                    if loss < best_loss:
                        best_r0, best_ylat, best_loss = float(r0), float(y_lat), loss
            step_r0 *= 0.35
            step_ylat *= 0.35
        weights, _ = _solve_similarity(samples, best_r0, best_ylat, camera_matrix=K, dist_coeffs=D)
        floor_cfg = floor_config or {}
        return cls(
            model_type='kinematic_similarity',
            r0_mm=best_r0,
            y_lat_mm=best_ylat,
            sim_a=float(weights[0]),
            sim_b=float(weights[1]),
            tx_mm=float(weights[2]),
            ty_mm=float(weights[3]),
            camera_matrix=K,
            dist_coeffs=D,
            camera_source=floor_cfg.get('camera_source'),
            resolution=floor_cfg.get('resolution'),
            camera_flip=floor_cfg.get('camera_flip', 0),
            camera_undistort=floor_cfg.get('camera_undistort', False),
            photo_z_cdeg=floor_cfg.get('photo_z_cdeg', 0),
            place_z_cdeg=DEFAULT_PLACE_Z_CDEG,
            reference_pixel=REFERENCE_PIXEL,
            metadata=metadata,
        )

    @classmethod
    def fit_affine(cls, samples, *, floor_config=None, camera_matrix=None, dist_coeffs=None, metadata=None):
        if len(samples) < 6:
            raise ValueError(f'至少需要 6 个样本以拟合仿射原点预测模型，当前 {len(samples)}')
        K = None if camera_matrix is None else np.asarray(camera_matrix, dtype=np.float64)
        D = None if dist_coeffs is None else np.asarray(dist_coeffs, dtype=np.float64).reshape(-1)
        best_r0, best_ylat, best_loss = 255.0, -15.0, float('inf')
        for r0 in np.linspace(220.0, 300.0, 17):
            for y_lat in np.linspace(-35.0, 20.0, 12):
                _, loss = _solve_affine(samples, float(r0), float(y_lat), camera_matrix=K, dist_coeffs=D)
                if loss < best_loss:
                    best_r0, best_ylat, best_loss = float(r0), float(y_lat), loss
        step_r0, step_ylat = 4.0, 4.0
        for _ in range(5):
            r0_grid = np.linspace(max(210.0, best_r0 - 2 * step_r0), min(310.0, best_r0 + 2 * step_r0), 9)
            yl_grid = np.linspace(max(-40.0, best_ylat - 2 * step_ylat), min(25.0, best_ylat + 2 * step_ylat), 9)
            for r0 in r0_grid:
                for y_lat in yl_grid:
                    _, loss = _solve_affine(samples, float(r0), float(y_lat), camera_matrix=K, dist_coeffs=D)
                    if loss < best_loss:
                        best_r0, best_ylat, best_loss = float(r0), float(y_lat), loss
            step_r0 *= 0.35
            step_ylat *= 0.35
        matrix, _ = _solve_affine(samples, best_r0, best_ylat, camera_matrix=K, dist_coeffs=D)
        floor_cfg = floor_config or {}
        return cls(
            model_type='kinematic_affine',
            r0_mm=best_r0,
            y_lat_mm=best_ylat,
            aff_xu=float(matrix[0, 0]),
            aff_xv=float(matrix[1, 0]),
            aff_yu=float(matrix[0, 1]),
            aff_yv=float(matrix[1, 1]),
            tx_mm=float(matrix[2, 0]),
            ty_mm=float(matrix[2, 1]),
            camera_matrix=K,
            dist_coeffs=D,
            camera_source=floor_cfg.get('camera_source'),
            resolution=floor_cfg.get('resolution'),
            camera_flip=floor_cfg.get('camera_flip', 0),
            camera_undistort=floor_cfg.get('camera_undistort', False),
            photo_z_cdeg=floor_cfg.get('photo_z_cdeg', 0),
            place_z_cdeg=DEFAULT_PLACE_Z_CDEG,
            reference_pixel=REFERENCE_PIXEL,
            metadata=metadata,
        )

    def validate_camera(self, camera):
        if self.camera_source is not None and self.camera_source != camera.source:
            raise ValueError('原点预测模型与当前相机设备不匹配')
        if self.resolution is not None and self.resolution != [camera.width, camera.height]:
            raise ValueError('原点预测模型与当前相机分辨率不匹配')
        if self.camera_flip != camera.flip or self.camera_undistort is not camera.undistort:
            raise ValueError('原点预测模型与当前相机翻转/去畸变设置不匹配')
        if self.photo_z_cdeg != 0:
            raise ValueError('原点预测模型要求拍照高度 photo_z_cdeg=0')

    @classmethod
    def fit_homography(cls, samples, *, floor_config=None, camera_matrix=None, dist_coeffs=None,
                       r0_mm=None, y_lat_mm=None, metadata=None):
        min_samples = 4 if (r0_mm is not None and y_lat_mm is not None) else 6
        if len(samples) < min_samples:
            raise ValueError(f'至少需要 {min_samples} 个样本以拟合单应性原点预测模型，当前 {len(samples)}')
        K = None if camera_matrix is None else np.asarray(camera_matrix, dtype=np.float64)
        D = None if dist_coeffs is None else np.asarray(dist_coeffs, dtype=np.float64).reshape(-1)
        if r0_mm is not None and y_lat_mm is not None:
            best_r0, best_ylat = float(r0_mm), float(y_lat_mm)
        else:
            best_r0, best_ylat, best_loss = 240.0, 0.0, float('inf')
            for r0 in np.linspace(220.0, 300.0, 17):
                for y_lat in np.linspace(-35.0, 20.0, 12):
                    _, loss = _solve_homography(samples, float(r0), float(y_lat), camera_matrix=K, dist_coeffs=D)
                    if loss < best_loss:
                        best_r0, best_ylat, best_loss = float(r0), float(y_lat), loss
            step_r0, step_ylat = 4.0, 4.0
            for _ in range(5):
                r0_grid = np.linspace(max(200.0, best_r0 - 2 * step_r0), min(320.0, best_r0 + 2 * step_r0), 9)
                yl_grid = np.linspace(max(-40.0, best_ylat - 2 * step_ylat), min(25.0, best_ylat + 2 * step_ylat), 9)
                for r0 in r0_grid:
                    for y_lat in yl_grid:
                        _, loss = _solve_homography(samples, float(r0), float(y_lat), camera_matrix=K, dist_coeffs=D)
                        if loss < best_loss:
                            best_r0, best_ylat, best_loss = float(r0), float(y_lat), loss
                step_r0 *= 0.35
                step_ylat *= 0.35
        H, loss = _solve_homography(samples, best_r0, best_ylat, camera_matrix=K, dist_coeffs=D)
        if H is None or not math.isfinite(loss):
            raise ValueError('无法拟合有效的单应性矩阵，请检查样本是否共线')
        floor_cfg = floor_config or {}
        return cls(
            model_type='kinematic_homography',
            r0_mm=best_r0,
            y_lat_mm=best_ylat,
            homography=H,
            camera_matrix=K,
            dist_coeffs=D,
            camera_source=floor_cfg.get('camera_source'),
            resolution=floor_cfg.get('resolution'),
            camera_flip=floor_cfg.get('camera_flip', 0),
            camera_undistort=floor_cfg.get('camera_undistort', False),
            photo_z_cdeg=floor_cfg.get('photo_z_cdeg', 0),
            place_z_cdeg=DEFAULT_PLACE_Z_CDEG,
            reference_pixel=REFERENCE_PIXEL,
            metadata=metadata,
        )

    def _undistort_pixel(self, u, v):
        if self.camera_matrix is not None and self.dist_coeffs is not None:
            return _undistort_with_intrinsics(u, v, self.camera_matrix, self.dist_coeffs)
        if self.radial_k1 == 0.0:
            return u, v
        cx = float(self.resolution[0]) * 0.5 if self.resolution else 640.0
        cy = float(self.resolution[1]) * 0.5 if self.resolution else 360.0
        du = u - cx
        dv = v - cy
        r2 = (du * du + dv * dv) / (cx * cx)
        factor = 1.0 + self.radial_k1 * r2
        return cx + du * factor, cy + dv * factor

    def predict_world(self, pixel, horizontal_cdeg=(0, 0)):
        u, v = self._undistort_pixel(float(pixel[0]), float(pixel[1]))
        if self.model_type == 'kinematic_homography':
            proj = self.homography @ np.array([u, v, 1.0], dtype=np.float64)
            if not np.isfinite(proj).all() or abs(proj[2]) < 1e-8:
                raise ValueError('单应性映射在此像素点奇异')
            wx_local = float(proj[0] / proj[2])
            wy_local = float(proj[1] / proj[2])
        else:
            wx_local = self.aff_xu * u + self.aff_xv * v + self.tx_mm
            wy_local = self.aff_yu * u + self.aff_yv * v + self.ty_mm
        yaw0_rad = math.radians(float(horizontal_cdeg[0]) / 300.0)
        reach0_mm = float(horizontal_cdeg[1]) * REACH_MM_PER_CDEG
        rx = wx_local + reach0_mm
        ry = wy_local
        c, s = math.cos(yaw0_rad), math.sin(yaw0_rad)
        return np.array([c * rx - s * ry, s * rx + c * ry], dtype=float)

    def predict_horizontal(self, pixel, horizontal_cdeg=(0, 0)):
        world = self.predict_world(pixel, horizontal_cdeg=horizontal_cdeg)
        return inverse_kinematics(world[0], world[1], self.r0_mm, self.y_lat_mm)

    def predict_target(self, pixel, *, horizontal_cdeg=(0, 0), calibration=None, follow_controller=True,
                       radial_offset_mm=0.0, tangent_offset_mm=0.0, yaw_offset_deg=0.0):
        yaw_deg, reach_mm = self.predict_horizontal(pixel, horizontal_cdeg=horizontal_cdeg)
        if radial_offset_mm or tangent_offset_mm:
            world = forward_kinematics(yaw_deg, reach_mm, self.r0_mm, self.y_lat_mm)
            ang = math.radians(yaw_deg)
            world = world + np.array([
                radial_offset_mm * math.cos(ang) - tangent_offset_mm * math.sin(ang),
                radial_offset_mm * math.sin(ang) + tangent_offset_mm * math.cos(ang),
            ], dtype=float)
            yaw_deg, reach_mm = inverse_kinematics(world[0], world[1], self.r0_mm, self.y_lat_mm)
        yaw_deg += float(yaw_offset_deg)
        if follow_controller:
            reach_mm = min(0.0, reach_mm)
            return [0, round(yaw_deg * 300), round(reach_mm / REACH_MM_PER_CDEG)]
        max_yaw = 90.0 if calibration is None else calibration.max_yaw
        max_reach = 120.0 if calibration is None else calibration.max_reach
        if not (-max_yaw <= yaw_deg <= max_yaw and -max_reach <= reach_mm <= 0.0):
            raise ValueError(f'原点预测目标超出已验证行程，旋转 {yaw_deg:.2f}°、伸缩 {reach_mm:.2f} mm')
        return [0, round(yaw_deg * 300), round(reach_mm / REACH_MM_PER_CDEG)]

    def to_dict(self):
        payload = dict(
            schema_version=1,
            model_type=self.model_type,
            camera_source=self.camera_source,
            resolution=self.resolution,
            camera_flip=self.camera_flip,
            camera_undistort=self.camera_undistort,
            photo_z_cdeg=self.photo_z_cdeg,
            place_z_cdeg=self.place_z_cdeg,
            reference_pixel=self.reference_pixel,
            r0_mm=self.r0_mm,
            y_lat_mm=self.y_lat_mm,
            sim_a=self.sim_a,
            sim_b=self.sim_b,
            tx_mm=self.tx_mm,
            ty_mm=self.ty_mm,
            metadata=self.metadata,
        )
        if self.model_type == 'kinematic_affine':
            payload.update(
                aff_xu=self.aff_xu,
                aff_xv=self.aff_xv,
                aff_yu=self.aff_yu,
                aff_yv=self.aff_yv,
            )
        elif self.model_type == 'kinematic_homography':
            payload['homography'] = self.homography.tolist()
        if self.radial_k1 != 0.0:
            payload['radial_k1'] = self.radial_k1
        if self.camera_matrix is not None and self.dist_coeffs is not None:
            payload['camera_matrix'] = self.camera_matrix.tolist()
            payload['dist_coeffs'] = self.dist_coeffs.tolist()
        return payload

    @classmethod
    def from_dict(cls, data, camera=None):
        mtype = data.get('model_type')
        if mtype not in cls.SUPPORTED_TYPES:
            raise ValueError(f'不支持的原点预测模型类型: {mtype}')
        model = cls(
            model_type=mtype,
            r0_mm=data['r0_mm'],
            y_lat_mm=data['y_lat_mm'],
            sim_a=data.get('sim_a'),
            sim_b=data.get('sim_b'),
            aff_xu=data.get('aff_xu'),
            aff_xv=data.get('aff_xv'),
            aff_yu=data.get('aff_yu'),
            aff_yv=data.get('aff_yv'),
            homography=data.get('homography'),
            radial_k1=data.get('radial_k1', 0.0),
            camera_matrix=data.get('camera_matrix'),
            dist_coeffs=data.get('dist_coeffs'),
            tx_mm=data.get('tx_mm', 0.0),
            ty_mm=data.get('ty_mm', 0.0),
            camera_source=data.get('camera_source'),
            resolution=data.get('resolution'),
            camera_flip=data.get('camera_flip', 0),
            camera_undistort=data.get('camera_undistort', False),
            photo_z_cdeg=data.get('photo_z_cdeg', 0),
            place_z_cdeg=data.get('place_z_cdeg', DEFAULT_PLACE_Z_CDEG),
            reference_pixel=data.get('reference_pixel'),
            metadata=data.get('metadata'),
        )
        if camera is not None:
            model.validate_camera(camera)
        return model


def load_origin_model(path, camera=None):
    data = json.loads(Path(path).read_text(encoding='utf-8'))
    return OriginPlacementModel.from_dict(data, camera=camera)


def labels_for(captures, calibration):
    samples = {n: {} for n in RINGS}
    for capture in captures:
        for label in capture['results']:
            n = label['ring']
            if (label.get('reference') != REFERENCE_PIXEL or not 0 <= label['error'] <= 4
                    or not 0 <= label['span'] <= 4 or abs(label['pose'][0] - DEFAULT_PLACE_Z_CDEG) > 180):
                continue
            observed = capture['predictions'][str(n)]
            if observed.get('forward_clamped') or 'pixel' not in observed:
                continue
            try:
                origin_pose = origin_for(capture, n)
            except ValueError:
                continue
            origin = calibration.world_point(origin_pose[1:], calibration.offset(
                observed['pixel'], coarse=True, margin_mm=80.))
            measured = calibration.world_point(label['pose'][1:], [0, 0])
            samples[n][capture['run']] = measured - origin
    return samples


def evaluate(samples):
    report = {}
    for ring, capture_samples in samples.items():
        tests = []
        for run, delta in capture_samples.items():
            train = [residual for other, residual in capture_samples.items() if other != run]
            if train:
                predicted_delta = np.median(train, axis=0)
                tests.append(dict(run=run, baseline_mm=float(np.linalg.norm(delta)),
                                  corrected_mm=float(np.linalg.norm(delta - predicted_delta))))
        report[ring] = dict(labels=len(capture_samples), held_out=tests)
    return report


def evaluate_kinematic_model(captures, calibration, *, include_jacobian_refined=True):
    """Zero-leakage leave-one-run-out cross-validation on accepted labels (and all clean samples)."""
    jacobian_all = fit_low_height_jacobian(captures) if include_jacobian_refined else None
    all_samples = extract_training_samples(
        captures, jacobian=jacobian_all, include_jacobian_refined=include_jacobian_refined)
    accepted_eval = []
    all_eval = []
    for sample in all_samples:
        run_id = sample['run']
        jac_cv = fit_low_height_jacobian(captures, exclude_run=run_id) if include_jacobian_refined else None
        train_samples = [
            s for s in extract_training_samples(
                captures, jacobian=jac_cv, include_jacobian_refined=include_jacobian_refined)
            if s['run'] != run_id
        ]
        if len(train_samples) < 4:
            continue
        model = OriginPlacementModel.fit(train_samples)
        pred_yaw, pred_reach = model.predict_horizontal(sample['pixel'])
        pred_world = forward_kinematics(pred_yaw, pred_reach, calibration.radius)
        true_world = forward_kinematics(sample['yaw_deg'], sample['reach_mm'], calibration.radius)
        base_world = calibration.world_point([0, 0], calibration.offset(sample['pixel'], coarse=True, margin_mm=80.))
        entry = dict(
            run=run_id,
            ring=sample['ring'],
            accepted=sample['accepted'],
            baseline_mm=float(np.linalg.norm(true_world - base_world)),
            corrected_mm=float(np.linalg.norm(pred_world - true_world)),
            dyaw_deg=round(pred_yaw - sample['yaw_deg'], 3),
            dreach_mm=round(pred_reach - sample['reach_mm'], 3),
        )
        all_eval.append(entry)
        if sample['accepted']:
            accepted_eval.append(entry)
    return dict(
        model_type=OriginPlacementModel.model_type,
        include_jacobian_refined=include_jacobian_refined,
        total_samples=len(all_samples),
        accepted_samples=len(accepted_eval),
        accepted_mean_mm=round(float(np.mean([e['corrected_mm'] for e in accepted_eval])), 3) if accepted_eval else None,
        accepted_max_mm=round(float(np.max([e['corrected_mm'] for e in accepted_eval])), 3) if accepted_eval else None,
        all_mean_mm=round(float(np.mean([e['corrected_mm'] for e in all_eval])), 3) if all_eval else None,
        all_max_mm=round(float(np.max([e['corrected_mm'] for e in all_eval])), 3) if all_eval else None,
        held_out_accepted=accepted_eval,
        held_out_all=all_eval,
    )


def predict_once(calibration, capture, samples, rings=RINGS):
    observations = capture['predictions']
    if any('pixel' not in observations.get(str(ring), {}) or not samples[ring] for ring in rings):
        raise ValueError('目标环须有原点环心和低位标签')
    targets = {}
    for ring in rings:
        pixel = observations[str(ring)]['pixel']
        offset = calibration.offset(pixel, coarse=True, margin_mm=80.)
        baseline = calibration.world_point(origin_for(capture, ring)[1:], offset)
        correction = np.median(list(samples[ring].values()), axis=0)
        point = baseline + correction
        _, yaw, reach = calibration.target(point)
        targets[ring] = dict(pixel=pixel, baseline_world_mm=baseline.tolist(),
                             corrected_world_mm=point.tolist(), correction_mm=correction.tolist(),
                             target_cdeg=[DEFAULT_PLACE_Z_CDEG, yaw, reach])
    return targets


def predict_once_kinematic(calibration, capture, model, rings=RINGS):
    observations = capture['predictions']
    if any('pixel' not in observations.get(str(ring), {}) for ring in rings):
        raise ValueError('目标环须有原点环心观测')
    targets = {}
    for ring in rings:
        origin_for(capture, ring)
        pixel = observations[str(ring)]['pixel']
        offset = calibration.offset(pixel, coarse=True, margin_mm=80.)
        baseline = calibration.world_point(origin_for(capture, ring)[1:], offset)
        yaw_deg, reach_mm = model.predict_horizontal(pixel)
        corrected_world = forward_kinematics(yaw_deg, reach_mm, calibration.radius)
        _, yaw_cdeg, reach_cdeg = model.predict_target(pixel, calibration=calibration, follow_controller=True)
        targets[ring] = dict(
            pixel=pixel,
            baseline_world_mm=baseline.tolist(),
            corrected_world_mm=corrected_world.tolist(),
            predicted_yaw_deg=round(yaw_deg, 3),
            predicted_reach_mm=round(reach_mm, 3),
            target_cdeg=[DEFAULT_PLACE_Z_CDEG, yaw_cdeg, reach_cdeg],
        )
    return targets


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--labels', type=Path)
    source.add_argument('--recordings', type=Path, help='包含各轮打标日志的目录')
    parser.add_argument('--floor', required=True, type=Path)
    parser.add_argument('--model-kind', choices=('kinematic', 'median'), default='kinematic',
                        help='预测模型类型：kinematic（全局运动学相似变换，默认）或 median（旧逐环中位偏置）')
    parser.add_argument('--strict-only', action='store_true',
                        help='仅使用低位残差 <= 4 px 的严格收敛样本，不使用低位雅可比补全样本')
    parser.add_argument('--export-model', type=Path, help='将拟合好的原点预测模型导出为 JSON 文件')
    parser.add_argument('--run', help='从这一次原点观测计算目标')
    parser.add_argument('--ring', type=int, choices=RINGS, help='只算指定环')
    parser.add_argument('--hold-out-run', action='store_true', help='预测时排除 --run 当轮的全部标签')
    args = parser.parse_args()
    if (args.ring is not None or args.hold_out_run) and not args.run:
        parser.error('--ring、--hold-out-run 须指定 --run')
    if args.export_model and args.model_kind != 'kinematic':
        parser.error('--export-model 仅支持 --model-kind kinematic')
    try:
        captures = (json.loads(args.labels.read_text()) if args.labels else
                    captures_from_recordings(args.recordings))
        floor = json.loads(args.floor.read_text())
        width, height = floor['resolution']
        camera = SimpleNamespace(source=floor['camera_source'], width=width, height=height,
                                 flip=floor['camera_flip'], undistort=floor['camera_undistort'])
        calibration = FloorCalibration(floor, camera, lower=False)
        if args.model_kind == 'median':
            samples = labels_for(captures, calibration)
            result = dict(mode='offline_candidate', model_kind='median',
                          validated_for_placement=False, reference_pixel=REFERENCE_PIXEL,
                          evaluation=evaluate(samples))
            if args.run:
                matches = [capture for capture in captures if capture['run'] == args.run]
                if len(matches) != 1:
                    raise ValueError(f'需要唯一的原点记录 {args.run}')
                result['run'] = args.run
                result['hold_out_run'] = args.hold_out_run
                training = ({ring: {run: delta for run, delta in by_run.items() if run != args.run}
                             for ring, by_run in samples.items()} if args.hold_out_run else samples)
                result['targets'] = predict_once(calibration, matches[0], training,
                                                 (args.ring,) if args.ring else RINGS)
        else:
            include_refined = not args.strict_only
            cv_report = evaluate_kinematic_model(
                captures, calibration, include_jacobian_refined=include_refined)
            jac_all = fit_low_height_jacobian(captures) if include_refined else None
            train_all = extract_training_samples(
                captures, jacobian=jac_all, include_jacobian_refined=include_refined)
            model_all = OriginPlacementModel.fit(
                train_all, floor_config=floor,
                metadata=dict(
                    source=str(args.recordings or args.labels),
                    include_jacobian_refined=include_refined,
                    total_samples=cv_report['total_samples'],
                    accepted_samples=cv_report['accepted_samples'],
                    loro_accepted_mean_mm=cv_report['accepted_mean_mm'],
                    loro_accepted_max_mm=cv_report['accepted_max_mm'],
                ))
            if args.export_model:
                args.export_model.parent.mkdir(parents=True, exist_ok=True)
                args.export_model.write_text(
                    json.dumps(model_all.to_dict(), ensure_ascii=False, indent=2, allow_nan=False) + '\n',
                    encoding='utf-8')
            result = dict(
                mode='origin_kinematic_model',
                model_kind='kinematic',
                reference_pixel=REFERENCE_PIXEL,
                model=model_all.to_dict(),
                evaluation=cv_report,
            )
            if args.run:
                matches = [capture for capture in captures if capture['run'] == args.run]
                if len(matches) != 1:
                    raise ValueError(f'需要唯一的原点记录 {args.run}')
                result['run'] = args.run
                result['hold_out_run'] = args.hold_out_run
                if args.hold_out_run:
                    jac_run = fit_low_height_jacobian(captures, exclude_run=args.run) if include_refined else None
                    train_run = [
                        s for s in extract_training_samples(
                            captures, jacobian=jac_run, include_jacobian_refined=include_refined)
                        if s['run'] != args.run
                    ]
                    model_use = OriginPlacementModel.fit(train_run, floor_config=floor)
                else:
                    model_use = model_all
                result['targets'] = predict_once_kinematic(
                    calibration, matches[0], model_use, (args.ring,) if args.ring else RINGS)
    except (OSError, KeyError, TypeError, ValueError) as exc:
        parser.error(str(exc))
    print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
