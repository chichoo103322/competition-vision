"""底盘到站微调模块（纯底盘微调，绝不触发任何云台抓取/放置动作）。

支持两类工位微调，统一通过电控 TYPE_VISION (0x30) 接口下发车体坐标系微调量：
1. 粗加工区 (103/106) 与暂存区 (104/107)：读取下视物料相机 /state 的 2 号环（或 1/3 号环中点），
   利用已标定的 OriginPlacementModel 计算与理想停靠像素的地面毫米偏差，让底盘微调对准。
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
from urllib.request import urlopen

import numpy as np

from tools.arm_ring_predict import load_origin_model

VISUAL_FINE_TUNE_WORKS = frozenset({103, 104, 106, 107})
HOME_FINE_TUNE_WORKS = frozenset({108})
FINE_TUNE_PHASE = 7


def _http_get_json(url, timeout=1.5):
    with urlopen(url, timeout=timeout) as resp:
        return json.loads(resp.read().decode('utf-8'))


def _wrap_deg(angle_deg):
    while angle_deg >= 180.0:
        angle_deg -= 360.0
    while angle_deg < -180.0:
        angle_deg += 360.0
    return angle_deg


def extract_center_ring_px(vision_state):
    """从 material-vision /state 提取 2 号环中心像素（若缺 2 号环则用 1/3 号环中点或 3 环中间值兜底）。"""
    rings = (vision_state or {}).get('rings') or []
    if not rings:
        return None, 'no_rings'
    by_id = {}
    for item in rings:
        pid = item.get('position_id')
        cx, cy = item.get('center_x'), item.get('center_y')
        if cx is None or cy is None:
            continue
        if pid in (1, 2, 3):
            by_id.setdefault(int(pid), []).append((float(cx), float(cy)))
    if len(by_id.get(2, ())) == 1:
        return by_id[2][0], 'position_2'
    if len(by_id.get(1, ())) == 1 and len(by_id.get(3, ())) == 1:
        p1, p3 = by_id[1][0], by_id[3][0]
        return (0.5 * (p1[0] + p3[0]), 0.5 * (p1[1] + p3[1])), 'midpoint_1_3'
    valid = [(float(r['center_x']), float(r['center_y']))
             for r in rings if r.get('center_x') is not None and r.get('center_y') is not None]
    if len(valid) == 3:
        valid.sort(key=lambda pt: pt[0])
        return valid[1], 'middle_of_three'
    return None, f'ambiguous_rings({len(valid)})'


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
                 fetch_vision=None, fetch_lidar=None,
                 origin_model=None, home_templates=None,
                 emit=lambda **_: None, clock=time.monotonic):
        self.client = client
        self.settings = dict(settings or {})
        self.start_zone = int(start_zone)
        self.emit = emit
        self.clock = clock

        self.vision_url = self.settings.get('vision_state_url', 'http://127.0.0.1:8090/state')
        self.lidar_url = self.settings.get('lidar_state_url', 'http://127.0.0.1:8766/state')
        self.fetch_vision = fetch_vision or (lambda: _http_get_json(self.vision_url))
        self.fetch_lidar = fetch_lidar or (lambda: _http_get_json(self.lidar_url))

        self.visual_works = set(self.settings.get('visual_works', sorted(VISUAL_FINE_TUNE_WORKS)))
        self.home_works = set(self.settings.get('home_works', sorted(HOME_FINE_TUNE_WORKS)))
        self.reference_ring2_px = tuple(float(v) for v in self.settings.get('reference_ring2_px', (685.0, 560.0)))
        self.visual_tolerance_mm = float(self.settings.get('visual_tolerance_mm', 6.0))
        self.home_tolerance_mm = float(self.settings.get('home_tolerance_mm', 15.0))
        self.home_yaw_tolerance_deg = float(self.settings.get('home_yaw_tolerance_deg', 1.5))
        self.max_step_mm = float(self.settings.get('max_step_mm', 140.0))
        self.max_yaw_deg = float(self.settings.get('max_yaw_deg', 12.0))
        self.max_attempts = int(self.settings.get('max_attempts', 2))
        self.move_timeout_s = float(self.settings.get('move_timeout_s', 12.0))
        self.legacy_grace_s = float(self.settings.get('legacy_grace_s', 0.45))
        self.observe_timeout_s = float(self.settings.get('observe_timeout_s', 4.0))
        self.arm_prepare_timeout_s = float(self.settings.get('arm_prepare_timeout_s', 12.0))
        self.settle_after_move_s = float(self.settings.get('settle_after_move_s', 0.5))
        self.arrival_tolerance_mm = float(self.settings.get('arrival_tolerance_mm', 150.0))

        # 相机世界坐标系到车体 (dx_forward, dy_left) 的方向符号配置，方便实车按需翻转/互换
        self.vision_swap_xy = bool(self.settings.get('vision_swap_xy', False))
        self.vision_sign_x = float(self.settings.get('vision_sign_x', 1.0))
        self.vision_sign_y = float(self.settings.get('vision_sign_y', 1.0))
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
        if work_id in self.visual_works and self.origin_model is not None:
            return True
        if work_id in self.home_works and self.start_zone in self.home_templates:
            return True
        return False

    def start(self, status):
        work_id = status['work_id']
        mode = 'visual_ring2' if work_id in self.visual_works else 'home_lidar_icp'
        now = self.clock()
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
            history=[],
        )
        self.emit(event='CHASSIS_FINETUNE_START', mode=mode, work_id=work_id,
                  point_index=status['point_index'])

    def _compute_visual_delta(self):
        state = self.fetch_vision()
        px, source = extract_center_ring_px(state)
        if px is None:
            return None, dict(reason=source)
        w_cur = self.origin_model.predict_world(px)
        w_ref = self.origin_model.predict_world(self.reference_ring2_px)
        dw = w_cur - w_ref
        raw_x, raw_y = (float(dw[1]), float(dw[0])) if self.vision_swap_xy else (float(dw[0]), float(dw[1]))
        dx_mm = self.vision_sign_x * raw_x
        dy_mm = self.vision_sign_y * raw_y
        return (dx_mm, dy_mm, 0.0), dict(ring_source=source, pixel=[round(px[0], 2), round(px[1], 2)])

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

        if act['attempts'] >= self.max_attempts:
            result = dict(
                mode=act['mode'], work_id=act['work_id'], point_index=act['point_index'],
                status='max_attempts_reached', attempts=act['attempts'], history=act['history'],
            )
            self._active = None
            self.emit(event='CHASSIS_FINETUNE_DONE', **result)
            return result

        # 视觉微调前须等云台从 PREPARING 伸回拍照原点 (WAIT_VISION)，避免在云台收起态读到空图
        if act['mode'] == 'visual_ring2' and hasattr(self.client, 'arm_status'):
            arm = self.client.arm_status()
            if arm.get('state_name') == 'PREPARING':
                if now - act['started_at'] < self.arm_prepare_timeout_s:
                    return None

        if act['observe_since'] is None:
            act['observe_since'] = now

        try:
            if act['mode'] == 'visual_ring2':
                delta, meta = self._compute_visual_delta()
                tol_mm, tol_yaw = self.visual_tolerance_mm, 999.0
            else:
                delta, meta = self._compute_home_lidar_delta()
                tol_mm, tol_yaw = self.home_tolerance_mm, self.home_yaw_tolerance_deg
        except OSError as exc:
            delta, meta = None, dict(reason=f'sensor_unreachable:{exc}')
            tol_mm, tol_yaw = self.visual_tolerance_mm, 999.0

        if delta is None:
            if now - act['observe_since'] < self.observe_timeout_s:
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
        if norm_mm <= tol_mm and abs(dyaw_deg) <= tol_yaw:
            # 偏差已在容差内，发 (0, 0, 0, conf=1000) 通知电控把里程计重置为工位真值
            self.client.vision(
                act['route_id'], act['point_index'], act['work_id'],
                dx_mm=0.0, dy_mm=0.0, dyaw_deg=0.0, confidence=1000,
            )
            act['history'].append(dict(
                attempt=act['attempts'], dx_mm=round(dx_mm, 2), dy_mm=round(dy_mm, 2),
                dyaw_deg=round(dyaw_deg, 2), action='reset_odom_only', meta=meta,
            ))
            result = dict(
                mode=act['mode'], work_id=act['work_id'], point_index=act['point_index'],
                status='aligned', attempts=act['attempts'], history=act['history'],
            )
            self._active = None
            self.emit(event='CHASSIS_FINETUNE_DONE', **result)
            return result

        if (abs(dx_mm) > self.max_step_mm or abs(dy_mm) > self.max_step_mm
                or abs(dyaw_deg) > self.max_yaw_deg):
            result = dict(
                mode=act['mode'], work_id=act['work_id'], point_index=act['point_index'],
                status='skipped_out_of_safety_limit', attempts=act['attempts'],
                dx_mm=round(dx_mm, 2), dy_mm=round(dy_mm, 2), dyaw_deg=round(dyaw_deg, 2),
                meta=meta, history=act['history'],
            )
            self._active = None
            self.emit(event='CHASSIS_FINETUNE_DONE', **result)
            return result

        act['attempts'] += 1
        self.client.vision(
            act['route_id'], act['point_index'], act['work_id'],
            dx_mm=round(dx_mm), dy_mm=round(dy_mm), dyaw_deg=round(dyaw_deg, 2),
            confidence=800,
        )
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
