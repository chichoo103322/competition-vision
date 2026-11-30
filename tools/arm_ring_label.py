"""Collect camera and encoder measurements for origin-to-ring calibration."""
import cv2
import numpy as np

from pi_vision.observation import RingObservationTimeout
from tools.arm_ring_trial import ORIGIN, REACH_MM_PER_CDEG, TRAY_PARK, RingTrial
from tools.arm_three_color_trial import FeedbackLevel


class RingLabelTrial(RingTrial):
    mode = 'horizontal_ring_label'

    def __init__(self, client, output, calibration, observer, *, get_frame, max_corrections=6, **timing):
        super().__init__(client, output, calibration, observer, lower=False,
                         max_corrections=max_corrections, **timing)
        self.get_frame = get_frame
        self.origin_overshoot_started = None

    def envelope(self, arm):
        super().envelope(arm)
        if abs(arm['z_cdeg']) > 135:
            raise RuntimeError('打标要求云台保持在标定拍照高度')

    def motion_feedback_level(self, arm, *, lower_z_cdeg=None, photo_return=False):
        forward_mm = arm['reach_cdeg'] * REACH_MM_PER_CDEG
        if (arm['state_name'] == 'ALIGNING' and arm['active_axis'] in (1, 2)
                and arm['target_yaw_cdeg'] == arm['target_reach_cdeg'] == 0
                and .4 < forward_mm <= .75):
            now = self.clock()
            if self.origin_overshoot_started is None:
                self.origin_overshoot_started = now
                self.record('ring_label_origin_settling', forward_mm=forward_mm)
            if now - self.origin_overshoot_started <= .5:
                self.envelope(dict(arm, reach_cdeg=0))
                return FeedbackLevel.SOFT
        self.envelope(arm)
        return FeedbackLevel.OK

    def align_to(self, target, *, before=None):
        self.origin_overshoot_started = None
        arm = self.checked_arm() if before is None else before
        self.envelope(arm)
        yaw, reach = arm['yaw_cdeg'], arm['reach_cdeg']
        yaw_step = abs(yaw - target[1])
        wide_yaw = yaw_step > 300 and max(yaw_step, abs(yaw), abs(target[1])) > 24000
        if arm.get('tray_enabled') and yaw_step and (reach < TRAY_PARK[2] or wide_yaw):
            # For a full ALIGN, work 102 checks the exact clearance pose before rotating.
            if abs(yaw) > self.calibration.max_yaw * 300:
                raise RuntimeError('当前旋转位置超出打标行程，不能先伸缩避让')
            clearance = [0, yaw, TRAY_PARK[2]]
            arm = super().align_to(clearance, before=arm)
        return super().align_to(target, before=arm)

    def sample(self, wanted, name, health, *, settle_s=0., timeout=15):
        floor = self.clock() + settle_s
        try:
            points = self.observer.observe(wanted, all_rings=len(wanted) == 3,
                                           floor=floor, health=health, timeout=timeout)
        except RingObservationTimeout as exc:
            if self.observer.identity is not None:
                _, epoch = self.observer.identity
                seq = self.observer.sequence
                frame = self.get_frame(epoch, seq)
                unconfirmed = f'unconfirmed_{name}'
                if frame is not None and cv2.imwrite(str(self.output / unconfirmed), frame):
                    self.record('ring_label_unconfirmed_frame', image=unconfirmed,
                                source_sequence=seq, reason=str(exc))
            raise
        session, epoch = self.observer.identity
        seq, stamp = self.observer.sequence, self.observer.acquired_at
        frame = self.get_frame(epoch, seq)
        arm = health()
        if not 0 <= self.clock() - stamp < .8:
            raise RuntimeError('打标环心观测已过期')
        if frame is None or not cv2.imwrite(str(self.output / name), frame):
            raise RuntimeError('未能保存该次环心观测对应的原图')
        return points, arm, dict(image=name, session_id=session, capture_epoch=epoch,
                                 source_sequence=seq, acquired_monotonic_s=stamp,
                                 confirmation_frames=self.observer.confirmation_frames,
                                 jitter_px=self.observer.jitter_px.copy())

    def capture_ring(self, position, target, predicted_world, max_origin_delta_mm, *, image_prefix=None):
        self.align_to(target)
        image_prefix = image_prefix or f'ring_{position}'
        tolerance_mm = self.calibration.limit_mm
        first_close_world = None
        for attempt in range(self.max_corrections + 1):
            try:
                points, arm, frame = self.sample({position}, f'{image_prefix}_{attempt:02d}.png',
                                                 self.observation_health, settle_s=.15)
            except RingObservationTimeout as exc:
                self.observation_health()
                if first_close_world is None:
                    return dict(status='near_observation_timeout', reason=str(exc))
                status = 'near_observation_timeout'
                break
            self.arrival_feedback_level(arm, target)
            horizontal = [arm['yaw_cdeg'], arm['reach_cdeg']]
            arrived_world = self.calibration.world_point(horizontal, [0, 0])
            commanded_world = self.calibration.world_point(target[1:], [0, 0])
            pixel = points[position]
            offset = self.calibration.offset(pixel, coarse=True, margin_mm=80.)
            close_world = self.calibration.world_point(horizontal, offset)
            residual = float(np.linalg.norm(offset))
            measured = dict(position=position, attempt=attempt, target_cdeg=target,
                            arm_cdeg=[arm['z_cdeg'], *horizontal], arm_tick=arm['tick'],
                            pixel=pixel.tolist(), residual_radial_tangent_mm=offset.tolist(),
                            residual_mm=residual, encoder_world_mm=arrived_world.tolist(),
                            encoder_tracking_delta_mm=(arrived_world - commanded_world).tolist(),
                            ring_world_mm=close_world.tolist(), frame=frame)
            self.record('ring_label_observation', **measured)
            if first_close_world is None:
                first = measured
                first_close_world = close_world
                if np.linalg.norm(close_world - predicted_world) > max_origin_delta_mm:
                    status = 'origin_close_mismatch'
                    break
            elif np.linalg.norm(close_world - first_close_world) > 6.:
                status = 'close_tracking_mismatch'
                break
            if residual <= tolerance_mm:
                status = 'converged'
                break
            if attempt == self.max_corrections:
                status = 'correction_budget_reached'
                break
            try:
                correction = self.ring_correction_target(arm, offset)
            except ValueError:
                status = 'correction_out_of_range'
                break
            if correction == target:
                status = 'no_legal_correction'
                break
            target = correction
            self.align_to(target, before=arm)
        return dict(status=status, first=first, final=measured,
                    association_limit_mm=max_origin_delta_mm,
                    origin_to_close_world_delta_mm=(first_close_world - predicted_world).tolist(),
                    initial_encoder_to_final_center_delta_mm=(close_world - first['encoder_world_mm']).tolist())

    def measurement_order(self, order):
        return order

    def sample_origin(self, order):
        return self.sample(set(order), 'origin.png', self.origin_health)

    def record_origin(self, order, points, arm, frame):
        origin_pose = [arm['z_cdeg'], arm['yaw_cdeg'], arm['reach_cdeg']]
        predictions = {}
        for position in order:
            if position not in points:
                predictions[position] = dict(position=position, reason='origin_ring_unconfirmed')
                continue
            pixel = points[position]
            row = dict(position=position, pixel=pixel.tolist())
            try:
                offset = self.calibration.offset(pixel, coarse=True, margin_mm=80.)
                world = self.calibration.world_point(origin_pose[1:], offset)
                yaw, reach = self.calibration.horizontal_coordinates(world)
                row.update(world_mm=world.tolist(), raw_yaw_deg=yaw, raw_reach_mm=reach,
                           forward_clamped=reach > 0.)
                row['target_cdeg'] = self.calibration.target(world, clamp_forward=True)
            except ValueError as exc:
                row['unreachable_reason'] = str(exc)
            predictions[position] = row
        self.record('ring_label_origin', arm_cdeg=origin_pose, arm_tick=arm['tick'], order=order,
                    frame=frame, predictions=predictions, tolerance_mm=self.calibration.limit_mm)
        return predictions

    def start_label_motion(self, arm, frame, test_id):
        if self.clock() - frame['acquired_monotonic_s'] >= .8:
            raise RuntimeError('打标原点观测已过期')
        work_id = 102 if arm.get('tray_enabled') else 103
        self.context = test_id, 0, work_id
        self.started = True
        self.client.arm_test_begin(test_id, work_id)
        self.wait_arm('WAIT_VISION', ('PREPARING',), target=ORIGIN)

    def measure_position(self, position, predictions):
        prediction = predictions[position]
        if 'target_cdeg' in prediction:
            world = np.array(prediction['world_mm'])
            neighbors = [np.linalg.norm(world - other['world_mm']) for n, other in predictions.items()
                         if n != position and 'world_mm' in other]
            # Allow calibration drift while keeping each close view near its own ring.
            association_limit = min(25., min(neighbors, default=100.) / 4)
            label = self.capture_ring(position, prediction['target_cdeg'], world, association_limit)
            aligned = label['status'] in ('converged', 'placement_reference_aligned')
            accepted = aligned and not prediction['forward_clamped']
        else:
            label, accepted = dict(status=prediction.get('reason', 'unreachable')), False
        row = dict(position=position, prediction=prediction, usable_for_fit=accepted, **label)
        self.results.append(row)
        self.record('ring_label_result', **row)
        if 'target_cdeg' in prediction:
            returned = self.align_to(ORIGIN)
            self.record('ring_label_return', position=position,
                        arm_cdeg=[returned[k] for k in ('z_cdeg', 'yaw_cdeg', 'reach_cdeg')])
        return row

    def run(self, order, test_id):
        self.wait_key()
        points, arm, frame = self.sample_origin(order)
        if not self._free_origin_context(arm) or arm.get('tray_uncertain'):
            raise RuntimeError('电控原点上下文或托盘状态未确认')
        predictions = self.record_origin(order, points, arm, frame)
        if any('target_cdeg' in prediction for prediction in predictions.values()):
            self.start_label_motion(arm, frame, test_id)
        for position in self.measurement_order(order):
            self.measure_position(position, predictions)
        return dict(mode=self.mode, order=order, origin_frame=frame,
                    tolerance_mm=self.calibration.limit_mm, positions=self.results,
                    measured_positions=sum('first' in row for row in self.results),
                    usable_for_fit=sum(row['usable_for_fit'] for row in self.results),
                    physical_place_completed=False)
