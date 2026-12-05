"""Numbered placement rings measured from independent circular edge layers."""
from dataclasses import replace
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .detectors.ring_detector import RingDetector
from .position_digits import DigitReader, NumberedRing, normalize


class PlacementRings:
    position_identity_enabled = True

    def __init__(self, resolution, *, allow_partial_edge=False, orientation_degrees=0,
                 allow_clipped_arcs=False):
        self.resolution = tuple(resolution)
        self.allow_partial_edge = allow_partial_edge
        self.allow_clipped_arcs = bool(allow_clipped_arcs)
        # Only the chassis camera uses the cheaper proposals. Arm placement
        # retains the existing detector and both use the original-image edges.
        width, height = self.resolution
        fast_proposals = self.allow_clipped_arcs and width >= 960 and height >= 540
        self._proposal_scale = 0.5 if fast_proposals else 1.0
        proposal_settings = dict(center_tolerance=22)
        if fast_proposals:
            proposal_settings.update(center_tolerance=11, center_merge_dist=20, min_radius=12.5,
                                     max_radius=200, min_work_width=1, min_work_height=1, refine_center=False)
        self.detector = RingDetector(min_rings_per_cluster=1, hollow_check=False, **proposal_settings)
        # The production reader retains its original templates and thresholds.
        self.reader = DigitReader(orientation_degrees)
        for directory in (
            Path('/usr/share/fonts/truetype/dejavu'),
            Path('/usr/share/fonts/truetype/liberation'),
            Path('/usr/share/fonts/truetype/liberation2'),
            Path('/System/Library/Fonts/Supplemental'),
        ):
            for name in ('DejaVuSans.ttf', 'LiberationSans-Regular.ttf', 'Arial.ttf'):
                path = directory / name
                if not path.is_file():
                    continue
                font = ImageFont.truetype(str(path), 64)
                for digit in self.reader.templates:
                    for stroke in (0, 1, 2):
                        canvas = Image.new('L', (96, 96))
                        ImageDraw.Draw(canvas).text((10, 4), str(digit), font=font,
                                                     fill=255, stroke_width=stroke)
                        self.reader.add_template(digit, normalize(cv2.threshold(np.asarray(canvas), 128, 255, cv2.THRESH_BINARY)[1]))

    def _propose_rings(self, frame):
        s = self._proposal_scale
        if s == 1.0:
            return self.detector.detect(frame)
        small = cv2.resize(
            frame,
            (int(round(frame.shape[1] * s)), int(round(frame.shape[0] * s))),
            interpolation=cv2.INTER_AREA,
        )
        inv = 1.0 / s
        return [
            replace(r, center_x=r.center_x * inv, center_y=r.center_y * inv, radius=r.radius * inv)
            for r in self.detector.detect(small)
        ]

    def detect(self, frame):
        if (frame.shape[1], frame.shape[0]) != self.resolution:
            raise ValueError('相机实际分辨率与放置测试配置不一致')
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        edges = cv2.Canny(gray, 45, 130)
        result = []
        partial_proposals = []
        for ring in self._propose_rings(frame):
            refined = fit_ring_center(edges, ring, allow_partial_edge=self.allow_partial_edge)
            if refined is None:
                if self.allow_clipped_arcs:
                    partial_proposals.append(ring)
                continue
            x, y, inner_radius = refined
            ring = replace(ring, center_x=x, center_y=y)
            # Crop out the dark inner ring before matching the printed digit.
            digit, score, margin, orientation = read_inner_digit(self.reader, gray, ring, inner_radius)
            result.append(NumberedRing(
                ring.ring_no, x, y, ring.confidence, ring.radius, digit, score, margin,
                'candidate' if digit else 'unreadable', 'ring_circle_center',
                orientation, 'independent_concentric_circle_fit'))
        full_ids = [r.position_id for r in result if r.position_status == 'candidate']
        if self.allow_clipped_arcs and sorted(full_ids) != [1, 2, 3]:
            for cx, cy, inner_radius, rep_radius in detect_clipped_edge_rings(edges, result):
                if any(np.hypot(cx - r.center_x, cy - r.center_y) < 50.0 for r in result):
                    continue
                pseudo = NumberedRing(1, cx, cy, 85, rep_radius)
                digit, score, margin, orientation = read_inner_digit(self.reader, gray, pseudo, inner_radius)
                result.append(NumberedRing(
                    1, cx, cy, 85, rep_radius, digit, score, margin,
                    'candidate' if digit else 'unreadable', 'ring_circle_center',
                    orientation, 'partial_concentric_arc_fit'))
            for ring in partial_proposals:
                if any(np.hypot(ring.center_x - r.center_x, ring.center_y - r.center_y) < 50.0 for r in result):
                    continue
                refined = fit_partial_ring_center(edges, ring.center_x, ring.center_y, ring.radius)
                if refined is None:
                    continue
                x, y, inner_radius = refined
                if any(np.hypot(x - r.center_x, y - r.center_y) < 50.0 for r in result):
                    continue
                ring = replace(ring, center_x=x, center_y=y)
                digit, score, margin, orientation = read_inner_digit(self.reader, gray, ring, inner_radius)
                result.append(NumberedRing(
                    ring.ring_no, x, y, ring.confidence, ring.radius, digit, score, margin,
                    'candidate' if digit else 'unreadable', 'ring_circle_center',
                    orientation, 'partial_concentric_arc_fit'))
        return result


def read_inner_digit(reader, gray, ring, inner_radius):
    half = int(inner_radius * .89)
    x, y = round(ring.center_x), round(ring.center_y)
    h, w = gray.shape
    if half < 10 or min(x, y, w-1-x, h-1-y) < half:
        return None, 0., 0., None
    crop = gray[y-half:y+half+1, x-half:x+half+1].copy()
    yy, xx = np.ogrid[-half:half+1, -half:half+1]
    background = int(np.percentile(crop, 80))
    crop[xx**2 + yy**2 > (inner_radius*.89)**2] = background
    # Pad so the existing reader's line removal and border tests keep full glyphs.
    crop = cv2.copyMakeBorder(crop, 5, 5, 5, 5, cv2.BORDER_CONSTANT, value=background)
    center = half + 5
    crop_ring = replace(ring, center_x=center, center_y=center, radius=(center+.1)/.55)
    upright = reader.read_detail(crop, crop_ring)
    if upright[0] is not None:
        return upright
    # Digits turn with the camera during arm yaw. The base reader already
    # searches right angles, so only cover the remaining ±45°.
    matches = {}
    for angle in (-45, -30, -15, 15, 30, 45):
        transform = cv2.getRotationMatrix2D((center, center), angle, 1)
        rotated = cv2.warpAffine(crop, transform, crop.shape[::-1], borderValue=background)
        digit, score, margin, orientation = reader.read_detail(rotated, crop_ring)
        if digit is not None and (digit not in matches or score > matches[digit][1]):
            matches[digit] = digit, score, margin, (orientation-angle) % 360
    ranked = sorted(matches.values(), key=lambda result: result[1], reverse=True)
    if len(ranked) == 1 or (ranked and ranked[0][1]-ranked[1][1] >= reader.min_margin):
        return ranked[0]
    return upright


def fit_ring_center(edges, ring, *, allow_partial_edge=False):
    """Reject disagreement between rings rather than using a coarse center."""
    x, y, radius = ring.center_x, ring.center_y, ring.radius
    h, w = edges.shape
    edge_margin = .82 if allow_partial_edge else 1.34
    if radius < 15 or min(x, y, w-1-x, h-1-y) < radius*edge_margin:
        return None
    angles = np.arange(180) * (2*np.pi/180)
    directions = np.column_stack((np.cos(angles), np.sin(angles)))
    step = .75
    radii = np.arange(radius*.66, radius*1.38, step)
    origin = np.array([x, y], dtype=float)
    fits = []
    for iteration in range(2):
        samples = origin + radii[:, None, None]*directions
        xs, ys = np.rint(samples).astype(np.int32).transpose(2, 0, 1)
        support = edges[np.clip(ys, 0, h-1), np.clip(xs, 0, w-1)] != 0
        if allow_partial_edge:
            support &= (0 <= xs) & (xs < w) & (0 <= ys) & (ys < h)
        strength = support.mean(axis=1)
        candidates = np.argsort(-strength)
        fits = []
        for k in candidates:
            if strength[k] < .12:
                break
            if any(abs(radii[k]-candidate) < max(2.5, radius*.035)
                   for candidate, *_ in fits):
                continue
            band = abs(radii-radii[k]) <= max(2.3, radius*(.10 if iteration == 0 else .04))
            nearest = np.argmin(np.where(support & band[:, None],
                                         abs(radii-radii[k])[:, None], np.inf), axis=0)
            angle = np.arange(len(angles))
            valid = support[nearest, angle] & band[nearest]
            if min(v.sum() for v in np.array_split(valid, 4)) < 7:
                continue
            points = np.column_stack((xs[nearest, angle], ys[nearest, angle]))[valid] - origin
            design = np.column_stack((2*points, np.ones(len(points))))
            dx, dy, c = np.linalg.lstsq(design, (points**2).sum(axis=1), rcond=None)[0]
            fit_radius = np.sqrt(max(0., c+dx*dx+dy*dy))
            residual = np.abs(np.linalg.norm(points-[dx, dy], axis=1)-fit_radius)
            if (fit_radius > 0 and np.hypot(dx, dy) <= radius*.18
                    and np.median(residual) <= max(1.45, radius*.023)):
                fits.append((radii[k], origin+[dx, dy], fit_radius))
        if len(fits) < 2:
            return None
        origin = np.median([f[1] for f in fits], axis=0)
    agreed = [(point, r) for _, point, r in fits
              if np.linalg.norm(point-origin) <= max(2.2, radius*.035)]
    if len(agreed) < 2 or np.ptp([r for _, r in agreed]) < radius*.09:
        return None
    center = np.median([point for point, _ in agreed], axis=0)
    return float(center[0]), float(center[1]), float(min(r for _, r in agreed))


def _angular_span_deg(angles_rad):
    """Return the circular arc span (0..360 deg) covered by a set of angles."""
    if len(angles_rad) < 2:
        return 0.0
    ordered = np.sort(np.mod(angles_rad, 2.0 * np.pi))
    gaps = np.diff(ordered)
    wrap_gap = (2.0 * np.pi) - (ordered[-1] - ordered[0])
    max_gap = float(max(gaps.max() if len(gaps) else 0.0, wrap_gap))
    return float(np.degrees(max(0.0, 2.0 * np.pi - max_gap)))


def _kasa_circle_fit(points):
    """Least-squares circle fit on (N, 2) array -> (cx, cy, radius, median_residual)."""
    pts = np.asarray(points, dtype=float)
    mean = pts.mean(axis=0)
    centered = pts - mean
    design = np.column_stack((2.0 * centered, np.ones(len(centered))))
    rhs = (centered ** 2).sum(axis=1)
    dx, dy, c = np.linalg.lstsq(design, rhs, rcond=None)[0]
    radius = float(np.sqrt(max(0.0, c + dx * dx + dy * dy)))
    if not np.isfinite(radius) or radius <= 0.0:
        return None
    cx, cy = float(mean[0] + dx), float(mean[1] + dy)
    residual = float(np.median(np.abs(np.hypot(pts[:, 0] - cx, pts[:, 1] - cy) - radius)))
    return cx, cy, radius, residual


def fit_partial_ring_center(edges, x, y, radius):
    """Fit concentric circular arcs clipped by any of the 4 image borders.

    Requires at least two distinct concentric layers with agreeing fitted centers
    so straight edges or background clutter cannot masquerade as a ring.
    """
    h, w = edges.shape
    radius = float(radius)
    if not np.isfinite(radius) or radius < 15.0:
        return None
    pad = max(30.0, radius * 0.70)
    if not (-pad <= x <= w - 1 + pad and -pad <= y <= h - 1 + pad):
        return None
    angles = np.arange(120) * (2.0 * np.pi / 120.0)
    directions = np.column_stack((np.cos(angles), np.sin(angles)))
    step = 1.0
    radii = np.arange(max(12.0, radius * 0.50), radius * 1.50, step)
    if len(radii) < 4:
        return None
    origin = np.array([float(x), float(y)], dtype=float)
    fits = []
    for iteration in range(3):
        samples = origin + radii[:, None, None] * directions
        xs, ys = np.rint(samples).astype(np.int32).transpose(2, 0, 1)
        in_bounds = (0 <= xs) & (xs < w) & (0 <= ys) & (ys < h)
        support = in_bounds & (edges[np.clip(ys, 0, h - 1), np.clip(xs, 0, w - 1)] != 0)
        visible_counts = in_bounds.sum(axis=1)
        with np.errstate(divide='ignore', invalid='ignore'):
            strength = np.where(visible_counts >= 16, support.sum(axis=1) / np.maximum(1, visible_counts), 0.0)
        candidates = np.argsort(-strength)
        fits = []
        for k in candidates:
            if strength[k] < 0.14:
                break
            if any(abs(radii[k] - candidate) < max(2.5, radius * 0.035)
                   for candidate, *_ in fits):
                continue
            band = abs(radii - radii[k]) <= max(2.5, radius * (0.14 if iteration == 0 else 0.045))
            nearest = np.argmin(np.where(support & band[:, None],
                                         abs(radii - radii[k])[:, None], np.inf), axis=0)
            angle_idx = np.arange(len(angles))
            valid = support[nearest, angle_idx] & band[nearest]
            if int(valid.sum()) < 12:
                continue
            pts = np.column_stack((xs[nearest, angle_idx], ys[nearest, angle_idx]))[valid]
            span_deg = _angular_span_deg(np.arctan2(pts[:, 1] - origin[1], pts[:, 0] - origin[0]))
            if span_deg < 85.0:
                continue
            fitted = _kasa_circle_fit(pts)
            if fitted is None:
                continue
            cx, cy, fit_radius, med_res = fitted
            if not (15.0 <= fit_radius <= max(h, w) * 0.65):
                continue
            if abs(fit_radius - radii[k]) > max(12.0, radii[k] * 0.25):
                continue
            if np.hypot(cx - origin[0], cy - origin[1]) > max(25.0, radius * 0.45):
                continue
            if med_res <= max(1.45, radius * 0.022):
                fits.append((radii[k], np.array([cx, cy], dtype=float), fit_radius))
        if len(fits) < 2:
            return None
        new_origin = np.median([f[1] for f in fits], axis=0)
        shift = float(np.linalg.norm(new_origin - origin))
        origin = new_origin
        if iteration >= 1 and shift < 1.5:
            break
    agreed = [(point, r) for _, point, r in fits
              if np.linalg.norm(point - origin) <= max(3.0, radius * 0.04)]
    if len(agreed) < 2 or np.ptp([r for _, r in agreed]) < max(6.0, radius * 0.08):
        return None
    cx, cy = np.median([point for point, _ in agreed], axis=0)
    if min(cx, cy, w - 1 - cx, h - 1 - cy) > max(r for _, r in agreed) + 3.0:
        return None
    return float(cx), float(cy), float(min(r for _, r in agreed))


def detect_clipped_edge_rings(edges, existing_rings):
    """Propose and verify concentric rings clipped by any image border when Hough misses them."""
    h, w = edges.shape
    contours, _ = cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    arc_candidates = []
    border_band = max(180, int(min(h, w) * 0.35))
    for contour in contours:
        if len(contour) < 30:
            continue
        pts = contour.reshape(-1, 2).astype(float)
        xmin, xmax = float(pts[:, 0].min()), float(pts[:, 0].max())
        ymin, ymax = float(pts[:, 1].min()), float(pts[:, 1].max())
        if max(xmax - xmin, ymax - ymin) < 28.0:
            continue
        if xmin > border_band and xmax < (w - 1 - border_band) and ymin > border_band and ymax < (h - 1 - border_band):
            continue
        if len(pts) > 120:
            pts = pts[np.linspace(0, len(pts) - 1, 120, dtype=int)]
        fitted = _kasa_circle_fit(pts)
        if fitted is None:
            continue
        cx, cy, r, med_res = fitted
        if not (25.0 <= r <= 320.0 and med_res <= 2.2):
            continue
        pad = max(30.0, r * 0.70)
        if not (-pad <= cx <= w - 1 + pad and -pad <= cy <= h - 1 + pad):
            continue
        span_deg = _angular_span_deg(np.arctan2(pts[:, 1] - cy, pts[:, 0] - cx))
        if span_deg < 35.0:
            continue
        arc_candidates.append((cx, cy, r))

    if len(arc_candidates) < 2:
        return []

    clusters = []
    for cx, cy, r in arc_candidates:
        placed = False
        for cluster in clusters:
            mx = float(np.median([item[0] for item in cluster]))
            my = float(np.median([item[1] for item in cluster]))
            if np.hypot(cx - mx, cy - my) <= 32.0:
                cluster.append((cx, cy, r))
                placed = True
                break
        if not placed:
            clusters.append([(cx, cy, r)])

    found = []
    for cluster in clusters:
        radii = [item[2] for item in cluster]
        if len(cluster) < 2 or (max(radii) - min(radii)) < 8.0:
            continue
        cx0 = float(np.median([item[0] for item in cluster]))
        cy0 = float(np.median([item[1] for item in cluster]))
        r0 = float(np.median(radii))
        if any(np.hypot(cx0 - r.center_x, cy0 - r.center_y) < 50.0 for r in existing_rings):
            continue
        if any(np.hypot(cx0 - fx, cy0 - fy) < 50.0 for fx, fy, *_ in found):
            continue
        refined = fit_partial_ring_center(edges, cx0, cy0, r0)
        if refined is not None:
            fx, fy, inner_r = refined
            found.append((fx, fy, inner_r, r0))
    return found
