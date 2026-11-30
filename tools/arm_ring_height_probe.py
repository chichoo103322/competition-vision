"""Acquire empty-claw images at the real placement height before calibrating it."""
from dataclasses import replace

import cv2
import numpy as np

from pi_vision.observation import RingObservationTimeout
from pi_vision.placement_rings import PlacementRings
from tools.arm_ring_label import RingLabelTrial
from tools.arm_ring_trial import DEFAULT_PLACE_Z_CDEG, ORIGIN, REACH_MM_PER_CDEG
from tools.arm_three_color_trial import ARRIVAL_TOLERANCES, ArmTrial, FeedbackLevel


def refine_placement_ring(frame, ring):
    """Use independently closed, concentric printed lines for the large low view."""
    edges = cv2.Canny(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), 45, 120)
    contours, _ = cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
    candidates = []
    radius = ring.radius
    seed = np.array([ring.center_x, ring.center_y])
    for contour in contours:
        if len(contour) < 130:
            continue
        center, axes, angle = cv2.fitEllipse(contour)
        minor, major = sorted(axes)
        if (minor < radius or major > 3 * radius or major > 1.19 * minor
                or np.linalg.norm(np.subtract(center, seed)) > .27 * radius):
            continue
        a = np.deg2rad(angle)
        c, s = np.cos(a), np.sin(a)
        normalized = ((contour[:, 0] - center) @ np.array([[c, -s], [s, c]])) / (np.array(axes) / 2)
        angles = np.arctan2(normalized[:, 1], normalized[:, 0])
        coverage = len(np.unique((np.floor((angles + np.pi) * 12 / np.pi).astype(int)) % 24))
        error = np.median(np.abs(np.linalg.norm(normalized, axis=1) - 1)) * minor / 2
        if coverage >= 20 and error <= 2.5:
            candidates.append((*center, (major + minor) / 4))
    if not candidates:
        return None
    samples = np.asarray(candidates)
    median = np.median(samples[:, :2], axis=0)
    agreed = samples[np.linalg.norm(samples[:, :2] - median, axis=1) <= 4]
    if len(agreed) < 2 or np.ptp(agreed[:, 2]) < .09 * radius:
        return None
    x, y = np.median(agreed[:, :2], axis=0)
    return replace(ring, center_x=float(x), center_y=float(y))


def select_placement_ring(position, candidates, previous_ring=None):
    matches = [ring for ring in candidates if ring.position_id == position]
    if len(matches) == 1:
        return matches[0]
    if matches or previous_ring is None:
        return None
    # After a bounded microstep, retain the already confirmed ID only for
    # a single nearby candidate with the same apparent size.
    nearby = [ring for ring in candidates
              if np.hypot(ring.center_x - previous_ring.center_x,
                          ring.center_y - previous_ring.center_y) <= 32
              and .85 <= ring.radius / previous_ring.radius <= 1.15]
    if (len(nearby) == 1 and nearby[0].position_id is None
            and nearby[0].digit_score >= .70 and nearby[0].digit_margin >= .08):
        return nearby[0]
    return None


class RingHeightProbe(RingLabelTrial):
    mode = 'placement_height_probe'

    def __init__(self, *args, get_preview_frame, positions=None, reference_pixel=None, **kwargs):
        super().__init__(*args, **kwargs)
        self.get_preview_frame = get_preview_frame
        self.positions = [int(n) for n in positions] if positions else None
        self.reference_pixel = None if reference_pixel is None else np.asarray(reference_pixel, dtype=float)
        self.detector = PlacementRings(self.observer.size) if reference_pixel is not None else None
        self.vertical_target = None
        self.lift_overshoot_started = None

    def measurement_order(self, order):
        return self.positions or order[:1]

    def sample_origin(self, order):
        if self.positions is None:
            return super().sample_origin(order)
        try:
            return self.sample(set(self.positions), 'origin.png', self.origin_health, timeout=6)
        except RingObservationTimeout:
            jpeg, _, _ = self.get_preview_frame()
            if jpeg:
                (self.output / 'unconfirmed_origin_preview.jpg').write_bytes(jpeg)
            if len(self.positions) == 1:
                raise
        for position in self.positions:
            try:
                return self.sample({position}, 'origin.png', self.origin_health, timeout=4)
            except RingObservationTimeout:
                continue
        raise RingObservationTimeout('原点位置未确认任何指定数字圆环')

    def motion_feedback_level(self, arm, *, lower_z_cdeg=None, photo_return=False):
        if self.vertical_target is None:
            return super().motion_feedback_level(arm, lower_z_cdeg=lower_z_cdeg,
                                                 photo_return=photo_return)
        z, yaw, reach = self.vertical_target
        # The measured lift briefly overshot zero by 0.21 mm. Require it to
        # settle; ALIGNED and all subsequent commands still use the normal limit.
        lifting_to_zero = z == 0 and arm['state_name'] == 'ALIGNING' and arm['active_axis'] == 0
        transient = lifting_to_zero and 135 < arm['z_cdeg'] <= 270
        if transient and self.lift_overshoot_started is None:
            self.lift_overshoot_started = self.clock()
        settling = transient and self.clock() - self.lift_overshoot_started <= .5
        max_z = 270 if settling else 135
        if (arm['target_yaw_cdeg'] != yaw or arm['target_reach_cdeg'] != reach
                or abs(arm['yaw_cdeg'] - yaw) > ARRIVAL_TOLERANCES[1]
                or abs(arm['reach_cdeg'] - reach) > ARRIVAL_TOLERANCES[2]
                or not DEFAULT_PLACE_Z_CDEG - 450 <= arm['z_cdeg'] <= max_z):
            raise RuntimeError('下降取景时的三个轴反馈超出已确认范围')
        return FeedbackLevel.SOFT if settling else FeedbackLevel.OK

    def move_z(self, arm, z_cdeg):
        yaw, reach = arm['yaw_cdeg'], arm['reach_cdeg']
        if (abs(yaw) > round(self.calibration.max_yaw * 300)
                or not -round(self.calibration.max_reach / REACH_MM_PER_CDEG) <= reach <= 0):
            raise RuntimeError('当前水平编码器位置超出下降取景范围')
        self.vertical_target = z_cdeg, yaw, reach
        self.lift_overshoot_started = None
        try:
            # Send the same live horizontal pose so the firmware schedules a Z-only ALIGN.
            target = [z_cdeg, yaw, reach]
            arrived = ArmTrial.align_to(self, target, before=arm)
            return arrived, target
        finally:
            self.vertical_target = None

    def held_pose(self, target):
        arm = self.checked_arm()
        if arm['state_name'] != 'ALIGNED' or arm['aligned_command_id'] != self.command:
            raise RuntimeError('下降取景位置未确认')
        self.arrival_feedback_level(arm, target)
        return arm

    def capture_at_height(self, position, attempt):
        upper = self.observation_health()
        _, low = self.move_z(upper, DEFAULT_PLACE_Z_CDEG)
        frames = []
        try:
            floor = self.clock() + .15
            deadline = floor + 4.
            last_sequence = 0
            while len(frames) < 3 and self.clock() < deadline:
                arm = self.held_pose(low)
                jpeg, sequence, stamp = self.get_preview_frame()
                if jpeg and sequence > last_sequence and floor < stamp <= self.clock():
                    image = f'ring_{position}_placement_height_{attempt:02d}_{len(frames)}.jpg'
                    (self.output / image).write_bytes(jpeg)
                    sample = dict(image=image, sequence=sequence, acquired_monotonic_s=stamp,
                                  arm_cdeg=[arm['z_cdeg'], arm['yaw_cdeg'], arm['reach_cdeg']],
                                  arm_tick=arm['tick'])
                    frames.append(sample)
                    self.record('ring_placement_height_frame', position=position, **sample)
                    last_sequence = sequence
                self.sleep(.06)
        finally:
            held = self.held_pose(low)
            self.move_z(held, 0)
        return dict(status='placement_height_captured' if len(frames) == 3 else 'placement_height_image_unconfirmed',
                    placement_target_cdeg=low, placement_frames=frames)

    def detect_ring(self, position, image, *, low_view=False, previous_ring=None):
        frame = cv2.imread(str(self.output / image))
        if frame is None:
            return None
        candidates = self.detector.detect(frame)
        if low_view:
            candidates = [refined for ring in candidates
                          if (refined := refine_placement_ring(frame, ring)) is not None]
        return select_placement_ring(position, candidates, previous_ring)

    def capture_ring(self, position, target, predicted_world, max_origin_delta_mm):
        photo = super().capture_ring(position, target, predicted_world, max_origin_delta_mm)
        if photo['status'] == 'origin_close_mismatch' and self.reference_pixel is not None:
            close_world = np.asarray(photo['first']['ring_world_mm'])
            if np.linalg.norm(close_world - predicted_world) <= 65.:
                try:
                    approach = self.calibration.target(close_world)
                except ValueError:
                    return dict(photo, status='photo_alignment_unconfirmed')
                self.record('ring_placement_photo_reapproach', position=position, target_cdeg=approach,
                            first_offset_mm=photo['origin_to_close_world_delta_mm'])
                initial = photo
                photo = super().capture_ring(position, approach, close_world, max_origin_delta_mm,
                                             image_prefix=f'ring_{position}_reapproach')
                photo['initial_photo_approach'] = initial
        if photo['status'] != 'converged':
            return dict(photo, status='photo_alignment_unconfirmed')
        photo['photo_status'] = photo['status']
        if self.reference_pixel is None:
            return dict(photo, **self.capture_at_height(position, 0))
        upper_ring = self.detect_ring(position, photo['final']['frame']['image'])
        iterations = []
        result = dict(photo, placement_reference_px=self.reference_pixel.tolist(),
                      placement_iterations=iterations)
        previous_ring = None
        for attempt in range(min(4, self.max_corrections) + 1):
            low = self.capture_at_height(position, attempt)
            frames = low['placement_frames']
            rings = [self.detect_ring(position, frame['image'], low_view=True, previous_ring=previous_ring)
                     for frame in frames]
            if len(rings) < 3 or any(ring is None for ring in rings):
                return dict(result, **dict(low, status='placement_ring_unconfirmed'))
            centers = np.array([[ring.center_x, ring.center_y] for ring in rings])
            pixel = np.median(centers, axis=0)
            error = pixel - self.reference_pixel
            spread = float(np.ptp(centers, axis=0).max())
            distance = float(np.linalg.norm(error))
            item = dict(low, attempt=attempt, center_px=pixel.tolist(), error_px=error.tolist(),
                        error_norm_px=distance, max_center_span_px=spread,
                        digit_confirmed_frames=sum(r.position_id == position for r in rings))
            iterations.append(item)
            self.record('ring_placement_reference_check', position=position, **item)
            if spread > 4.:
                return dict(result, status='placement_ring_unstable')
            previous_ring = replace(rings[0], center_x=pixel[0], center_y=pixel[1])
            if distance <= 4.:
                center_pose = np.median([frame['arm_cdeg'] for frame in frames], axis=0)
                world = self.calibration.world_point(center_pose[1:], [0, 0])
                return dict(result, status='placement_reference_aligned',
                            placement_center_pose_cdeg=center_pose.tolist(),
                            origin_prediction_delta_mm=(world - predicted_world).tolist())
            if attempt == min(4, self.max_corrections):
                return dict(result, status='placement_reference_tolerance_unmet')
            scale = 0. if upper_ring is None else float(np.median([r.radius for r in rings])) / upper_ring.radius
            if not 1.25 <= scale <= 4.:
                return dict(result, status='placement_correction_scale_unconfirmed')
            # Scale the low-view error back to the photo-height local map. The
            # next actual descent must verify the direction and the final error.
            high_ref = np.asarray(photo['final']['pixel'])
            try:
                offset = self.calibration.offset(high_ref + error / scale, coarse=True) - self.calibration.offset(high_ref)
                arm = self.observation_health()
                correction = self.ring_correction_target(arm, offset)
            except ValueError:
                return dict(result, status='placement_correction_out_of_range')
            if correction[1:] == [arm['yaw_cdeg'], arm['reach_cdeg']]:
                return dict(result, status='placement_no_legal_correction')
            self.align_to(correction, before=arm)


class SequentialRingHeightProbe(RingHeightProbe):
    """Take each target's origin observation after the previous test has returned."""

    mode = 'sequential_placement_height_probe'

    def __init__(self, *args, task_code=None, station=None, **kwargs):
        super().__init__(*args, **kwargs)
        self.task_code, self.station = task_code, station

    def sampling_origin_health(self):
        if self.started:
            arm = self.observation_health()
            self.arrival_feedback_level(arm, ORIGIN)
            chassis = self.client.status()
            if (chassis['state_name'] != 'EMPTY' or chassis['fault'] or chassis['chassis_fault']):
                raise RuntimeError('底盘未处于无故障 EMPTY 状态')
        else:
            arm = self.origin_health()
            if not self._free_origin_context(arm):
                raise RuntimeError('电控原点上下文未确认')
        if arm.get('tray_uncertain'):
            raise RuntimeError('托盘状态未确认')
        return arm

    def run(self, order, test_id):
        selected = self.positions or order
        self.record('ring_sequence_label_start', order=selected, task_code=self.task_code,
                    station=self.station, reference_px=self.reference_pixel.tolist(),
                    placement_z_cdeg=DEFAULT_PLACE_Z_CDEG)
        self.wait_key()
        for position in selected:
            try:
                points, arm, frame = self.sample({position}, f'origin_ring_{position}.png',
                                                 self.sampling_origin_health, settle_s=.15)
            except RingObservationTimeout as exc:
                self.record('ring_label_origin_unconfirmed', position=position, reason=str(exc))
                break
            predictions = self.record_origin([position], points, arm, frame)
            if 'target_cdeg' in predictions[position] and not self.started:
                self.start_label_motion(arm, frame, test_id)
            row = self.measure_position(position, predictions)
            if row['status'] != 'placement_reference_aligned':
                break
        return dict(mode=self.mode, order=selected, task_code=self.task_code, station=self.station,
                    positions=self.results, completed=len(self.results) == len(selected)
                    and all(r['status'] == 'placement_reference_aligned' for r in self.results),
                    physical_place_completed=False)
