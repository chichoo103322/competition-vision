from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from tools.arm_ring_trial import (
    FloorCalibration, RingObserver, RingTrial, match_calibration_rings, placement_order,
)
from pi_vision.placement_rings import PlacementRings
from test_arm_three_color_trial import Plant


def test_numbered_concentric_fit_independently_of_layout():
    image = np.full((720, 1280, 3), 238, np.uint8)
    layout = {3: (250, 344), 1: (640, 360), 2: (1030, 376)}
    for n, (x, y) in layout.items():
        for radius in (45, 55, 65, 75, 85):
            for angle in range(0, 360, 45):
                cv2.ellipse(image, (x, y), (radius, radius), 0, angle, angle+32, (0, 0, 0), 2)
        (w, h), _ = cv2.getTextSize(str(n), cv2.FONT_HERSHEY_SIMPLEX, 1.4, 2)
        cv2.putText(image, str(n), (x-w//2, y+h//2), cv2.FONT_HERSHEY_SIMPLEX, 1.4, (0, 0, 0), 2)
    points = {r.position_id: (r.center_x, r.center_y)
              for r in PlacementRings((1280, 720)).detect(image)}
    assert set(points) == set(layout)
    assert all(np.linalg.norm(np.subtract(points[n], layout[n])) < 1.5 for n in layout)


def test_digit_at_rotated_claw_view():
    patch = np.full((155, 155), 240, np.uint8)
    cv2.putText(patch, '3', (57, 97), cv2.FONT_HERSHEY_SIMPLEX, 1.55, 20, 3)
    transform = cv2.getRotationMatrix2D((77, 77), 43, 1.)
    patch = cv2.warpAffine(patch, transform, (155, 155), borderValue=240)
    frame = np.full((360, 640, 3), 240, np.uint8)
    frame[103:258, 243:398] = cv2.cvtColor(patch, cv2.COLOR_GRAY2BGR)
    for radius in (54, 65, 75, 85):
        cv2.circle(frame, (320, 180), radius, (20, 20, 20), 2)
    found = [r for r in PlacementRings((640, 360)).detect(frame) if r.position_id == 3]
    assert len(found) == 1
    assert np.linalg.norm([found[0].center_x-320, found[0].center_y-180]) < 1.5


@pytest.fixture
def calibration_data():
    camera = SimpleNamespace(source='/dev/camera', width=1280, height=720, flip=0, undistort=False)
    # Synthetic camera frame: x moves tangentially, y moves radially.
    def point(x, y):
        return [x, y, (y-360)/5, (x-640)/5]
    config = dict(camera_source=camera.source, resolution=[1280, 720], camera_flip=0,
                  camera_undistort=False, photo_z_cdeg=0, origin_radius_mm=230,
                  max_abs_yaw_deg=30, max_retraction_mm=60, clear_downstroke_mm=100,
                  fit_points=[point(x, y) for x in (80,1200) for y in (80,650)],
                  check_points=[point(380,240), point(850,380)])
    return camera, config


def test_task_group_and_independent_ground_checks(calibration_data):
    assert placement_order(None, '156+123+516+231', 'batch2-processing') == [2, 3, 1]
    with pytest.raises(ValueError):
        placement_order('112', None, None)
    camera, config = calibration_data
    config['check_points'][0][2] += 3
    with pytest.raises(ValueError, match='1 mm'):
        FloorCalibration(config, camera, lower=True)


def test_relaxed_floor_calibration_is_for_horizontal_inspection(calibration_data):
    camera, config = calibration_data
    config['check_points'][0][2] += 2.5
    config['validation_limit_mm'] = 3
    assert FloorCalibration(config, camera, lower=False).limit_mm == 3
    with pytest.raises(ValueError, match='仅供水平'):
        FloorCalibration(config, camera, lower=True)
    assert FloorCalibration(config, camera, lower=True, confirmed_downstroke_mm=100).limit_mm == 3


def test_coarse_only_boundary_margin(calibration_data):
    camera, config = calibration_data
    calibration = FloorCalibration(config, camera, lower=False)
    assert np.isfinite(calibration.offset([640, 653], coarse=True)).all()
    with pytest.raises(ValueError, match='超出已标定'):
        calibration.offset([640, 653])
    with pytest.raises(ValueError, match='超出已标定'):
        calibration.offset([640, 665], coarse=True)


def test_local_correction_at_forward_stop_still_rotates(calibration_data):
    camera, config = calibration_data
    calibration = FloorCalibration(config, camera, lower=False)
    angle = np.deg2rad(-25)
    point = 230.17*np.array([np.cos(angle), np.sin(angle)])
    with pytest.raises(ValueError, match='超出已验证'):
        calibration.target(point)
    assert calibration.target(point, local_correction=True) == [0, -7500, 0]
    with pytest.raises(ValueError, match='超出已验证'):
        calibration.target(1.1*point, local_correction=True)


class RingPlant(Plant):
    def __init__(self):
        super().__init__()
        self.keys = False
        self.arm_events = []
        self.arm_generation = 0
        self.arm['opcode'] = 1

    def status(self):
        return dict(state_name='EMPTY', fault=0, chassis_fault=0)

    def arm_status(self):
        if self.now >= 100.2 and not self.keys:
            self.arm_events.append(dict(self.arm, state_name='ZEROING', tick=100200))
            self.arm_generation += 1
            self.keys = True
        current = dict(self.arm, tick=round(self.now*1000))
        self.arm_events.append(current)
        self.arm_generation += 1
        return current


@pytest.mark.parametrize('key_pressed', [False, True])
def test_key_wait_requires_new_origin_even_if_zeroing_was_too_short(
        tmp_path, calibration_data, key_pressed):
    plant = RingPlant()
    plant.keys = True  # Do not synthesize a ZEROING report.
    camera, config = calibration_data
    calibration = FloorCalibration(config, camera, lower=False)
    plant.arm_events.append(dict(plant.arm, state_name='ZEROING', tick=100010))
    plant.arm_generation += 1
    original_status = plant.arm_status

    def status():
        if key_pressed and .07 < plant.now-100 < .15:
            plant.arm.update(state_name='NEED_ORIGIN', origins_valid=False)
        elif plant.now-100 >= .15:
            plant.arm.update(state_name='READY', origins_valid=True)
        return original_status()

    plant.arm_status = status
    trial = RingTrial(plant, tmp_path, calibration, None, lower=False,
                      clock=lambda: plant.now, sleep=plant.sleep)
    if key_pressed:
        trial.wait_key(timeout=.35)
    else:
        with pytest.raises(TimeoutError, match='新 KEY'):
            trial.wait_key(timeout=.35)
    assert plant.calls == []


@pytest.mark.parametrize('is_lower', [False, True])
def test_three_ring_trial_checks_reachable_starts_on_fresh_key_and_returns(
        tmp_path, calibration_data, is_lower):
    plant = RingPlant()
    camera, config = calibration_data
    calibration = FloorCalibration(config, camera, lower=is_lower)
    points = {1: np.array([425., 175.]), 2: np.array([640., 225.]), 3: np.array([860., 175.])}
    world = {n: calibration.world_point([0, 0], calibration.offset(p)) for n,p in points.items()}

    class Observation:
        acquired_at = 0.

        def observe(self, wanted, *, floor, health, **_):
            health()
            assert plant.keys
            plant.now = max(floor+.25, plant.now)
            self.acquired_at = plant.now
            if len(wanted) == 3:
                assert plant.calls == []
                return points
            angle = np.deg2rad(plant.arm['yaw_cdeg']/300)
            c, s = np.cos(angle), np.sin(angle)
            rotation_back = np.array([[c, s], [-s, c]])
            return {n: (rotation_back @ world[n] - calibration.world_point(
                [0, plant.arm['reach_cdeg']], [0, 0]))[::-1]*5+[640,360] for n in wanted}

    result = RingTrial(plant, tmp_path, calibration, Observation(), lower=is_lower,
                       simulate_grip=is_lower,
                       clock=lambda:plant.now, sleep=plant.sleep).run([2, 3, 1], 1234)
    assert [item['position'] for item in result['positions']] == [2,3,1]
    assert sum(c[0]=='pick' for c in plant.calls) == (3 if is_lower else 0)
    assert sum(c[0]=='simulated_grip_done' for c in plant.calls) == (3 if is_lower else 0)
    assert all(item['simulated_grip'] == is_lower and not item['physical_grasp_completed']
               for item in result['positions'])
    assert sum(c[0]=='align' and c[-3:]==(0,0,0) for c in plant.calls) == 3
    assert all(np.linalg.norm(item['residual_mm']) <= 1 for item in result['positions'])


def test_observer_rejects_duplicate_id_and_old_frame():
    now = [30.]
    calls = [0]

    def snapshot():
        calls[0] += 1
        seq = calls[0] if calls[0] <= 5 else 6
        ids = [1, 1, 3] if calls[0] <= 5 else [1, 2, 3]
        return dict(
            session_id='test', capture=dict(valid=True, epoch=0),
            preview=dict(source_width=1280, source_height=720),
            ring_observation=dict(valid=True, capture_epoch=0, source_sequence=seq,
                                  acquired_monotonic_s=now[0]),
            rings=[dict(position_id=n, center_x=200*n, center_y=350, digit_score=.9,
                        point_kind='ring_circle_center') for n in ids])

    observer = RingObserver(snapshot, [1280,720], clock=lambda:now[0],
                            sleep=lambda duration: now.__setitem__(0, now[0]+duration))
    with pytest.raises(TimeoutError):
        observer.observe({1,2,3}, all_rings=True, floor=now[0], timeout=1)


@pytest.mark.parametrize('jitter', [0, 4])
def test_observer_uses_full_stable_interval_at_25_hz(jitter):
    now = [0.]
    seq = [0]

    def snapshot():
        seq[0] += 1
        x = 200 + jitter * (seq[0] % 2)
        return dict(session_id='test', capture=dict(valid=True, epoch=0),
                    preview=dict(source_width=1280, source_height=720),
                    ring_observation=dict(valid=True, capture_epoch=0, source_sequence=seq[0],
                                          acquired_monotonic_s=now[0]),
                    rings=[dict(position_id=1, center_x=x, center_y=350, digit_score=.9,
                                point_kind='ring_circle_center')])

    observer = RingObserver(snapshot, [1280, 720], clock=lambda: now[0],
                            sleep=lambda dt: now.__setitem__(0, now[0]+dt))
    if jitter:
        with pytest.raises(TimeoutError):
            observer.observe({1}, floor=0, timeout=.5)
    else:
        assert observer.observe({1}, floor=0, timeout=.5)[1].tolist() == [200, 350]
        assert observer.confirmation_frames >= 7 and observer.span_s >= .25


def test_calibration_only_tracks_previously_verified_unreadable_ring():
    anchors = {3: [300, 400], 2: [640, 400], 1: [980, 400]}
    rings = [dict(position_id=n, center_x=x, center_y=440, point_kind='ring_circle_center')
             for n, x in [(1, 920), (None, 580), (3, 240)]]
    rings.append(dict(position_id=None, center_x=800, center_y=670, point_kind='ring_circle_center'))
    assert match_calibration_rings(rings, anchors)[2].tolist() == [580, 440]
    rings[3].update(center_x=650, center_y=400)
    assert match_calibration_rings(rings, anchors) == {}
    rings[3].update(center_x=800, center_y=670)
    rings[1]['position_id'] = 3
    assert match_calibration_rings(rings, anchors) == {}
    rings[1]['position_id'] = None
    rings[1]['center_x'] = 475
    assert match_calibration_rings(rings, anchors) == {}


class RealTrayRingPlant(RingPlant):
    def __init__(self):
        super().__init__()
        self.arm.update(
            state_name='READY_LEAVE',
            origins_valid=True,
            standalone_test_mode=True,
            tray_enabled=True,
            tray_uncertain=False,
            grip_done_required=True,
            tray_count=3,
            destination_slot=0,
            z_cdeg=0,
            yaw_cdeg=0,
            reach_cdeg=-19098,
        )
        self.placed_slots = []
        self.reloaded_count = 0

    def arm_status(self):
        return dict(self.arm, tick=round(self.now * 1000))

    def arm_test_begin(self, test_id, work_id):
        assert self.arm['state_name'] in ('READY', 'READY_LEAVE')
        self.calls.append(('test_begin', test_id, work_id))
        self.arm.update(route_id=test_id, point_index=0, work_id=work_id,
                        command_id=1, aligned_command_id=0, opcode=6,
                        tray_count=3 if work_id in (103, 104) else self.arm['tray_count'],
                        state_name='WAIT_VISION')

    def arm_tray_place(self, route_id, point_index, work_id, command_id, slot, z_deg, yaw_deg, reach_deg):
        assert self.arm['state_name'] in ('WAIT_VISION', 'PLACED')
        assert self.arm['tray_count'] > 0
        self.calls.append(('tray_place', slot, round(z_deg * 100), round(yaw_deg * 100), round(reach_deg * 100)))
        self.placed_slots.append(slot)
        self.arm.update(command_id=command_id, opcode=7, destination_slot=slot,
                        tray_count=self.arm['tray_count'] - 1,
                        z_cdeg=0, yaw_cdeg=0, reach_cdeg=-19098,
                        state_name='PLACED')

    def arm_align(self, route_id, point_index, work_id, command_id, z_deg, yaw_deg, reach_deg):
        assert work_id == 102 or len(self.placed_slots) == 3, 'STM32 rejects CMD_ALIGN before all 3 items are placed'
        self.calls.append(('align', work_id, round(z_deg * 100), round(yaw_deg * 100), round(reach_deg * 100)))
        z, yaw, reach = round(z_deg * 100), round(yaw_deg * 100), round(reach_deg * 100)
        self.arm.update(command_id=command_id, aligned_command_id=command_id, opcode=2,
                        z_cdeg=z, yaw_cdeg=yaw, reach_cdeg=reach,
                        target_z_cdeg=z, target_yaw_cdeg=yaw, target_reach_cdeg=reach,
                        state_name='ALIGNED')

    def arm_tray_reload_pick(self, route_id, point_index, work_id, command_id, slot, pick_z_deg, aligned_id):
        assert self.arm['state_name'] == 'ALIGNED'
        assert aligned_id == self.arm['aligned_command_id']
        assert slot == self.placed_slots[self.reloaded_count]
        z_cdeg = round(pick_z_deg * 100)
        assert z_cdeg < self.arm['z_cdeg']
        self.calls.append(('tray_reload_pick', slot, z_cdeg, aligned_id))
        self.arm.update(command_id=command_id, opcode=8, destination_slot=slot,
                        z_cdeg=z_cdeg, target_z_cdeg=z_cdeg, state_name='WAIT_GRIP')

    def arm_grip_done(self, route_id, point_index, work_id, command_id, aligned_id):
        assert self.arm['state_name'] == 'WAIT_GRIP'
        assert aligned_id == self.arm['aligned_command_id']
        self.reloaded_count += 1
        self.calls.append(('grip_done', aligned_id))
        self.arm.update(command_id=command_id, opcode=4,
                        tray_count=self.arm['tray_count'] + 1,
                        z_cdeg=0, yaw_cdeg=0, reach_cdeg=-19098,
                        state_name='PICKED')

    def arm_finish(self, route_id, point_index, work_id, command_id):
        if work_id == 102:
            assert self.arm['tray_count'] == 3
        elif work_id == 103:
            assert self.reloaded_count == 3 and self.arm['tray_count'] == 3
        else:
            assert len(self.placed_slots) == 3 and self.arm['tray_count'] == 0
        self.calls.append(('finish', work_id))
        self.arm.update(command_id=command_id, opcode=5,
                        z_cdeg=0, yaw_cdeg=0, reach_cdeg=-19098,
                        state_name='READY_LEAVE')


@pytest.mark.parametrize('reload_after_place', [True, False])
@pytest.mark.parametrize('start_state,start_count', [('READY_LEAVE', 3), ('READY', 0)])
def test_real_tray_processing_places_and_optionally_reloads_from_ready_leave(
        tmp_path, calibration_data, reload_after_place, start_state, start_count):
    plant = RealTrayRingPlant()
    plant.arm.update(state_name=start_state, tray_count=start_count,
                     reach_cdeg=-19098 if start_state == 'READY_LEAVE' else 0)
    camera, config = calibration_data
    calibration = FloorCalibration(config, camera, lower=False)
    # Visible from TRAY_PARK or ORIGIN: offsets inside calibrated patch
    points = {1: np.array([425., 480.]), 2: np.array([640., 510.]), 3: np.array([860., 480.])}

    class FastObs:
        acquired_at = 0.
        confirmation_frames = 3
        jitter_px = {1: 0.2, 2: 0.3, 3: 0.1}

        def observe(self, wanted, *, floor, health, **_):
            health()
            plant.now = max(floor + .06, plant.now)
            self.acquired_at = plant.now
            if len(wanted) == 3:
                return points
            # In close-up survey, return centered pixel [640, 360] (0 mm residual)
            return {n: np.array([640., 360.]) for n in wanted}

    trial = RingTrial(plant, tmp_path, calibration, FastObs(), lower=False,
                      real_tray=True, place_z_cdeg=-90000, reload_z_cdeg=-92000,
                      reload_after_place=reload_after_place,
                      clock=lambda: plant.now, sleep=plant.sleep)
    result = trial.run([2, 3, 1], 5678)
    assert result['work_id'] == (103 if reload_after_place else 104)
    assert result['order'] == [2, 3, 1]
    assert [c[1] for c in plant.calls if c[0] == 'tray_place'] == [2, 3, 1]
    assert all(c[2] == -90000 for c in plant.calls if c[0] == 'tray_place')
    if reload_after_place:
        assert [c[1] for c in plant.calls if c[0] == 'tray_reload_pick'] == [2, 3, 1]
        assert all(c[2] == -92000 for c in plant.calls if c[0] == 'tray_reload_pick')
        assert result['final_arm']['tray_count'] == 3
    else:
        assert not any(c[0] == 'tray_reload_pick' for c in plant.calls)
        assert result['final_arm']['tray_count'] == 0
    assert result['final_arm']['state_name'] == 'READY_LEAVE'


def test_reobserve_between_places_updates_target_and_reuses_for_reload(tmp_path, calibration_data):
    plant = RealTrayRingPlant()
    plant.arm.update(state_name='READY', tray_count=0, reach_cdeg=0)
    camera, config = calibration_data
    calibration = FloorCalibration(config, camera, lower=False)
    initial_points = {1: np.array([425., 480.]), 2: np.array([640., 510.]), 3: np.array([860., 480.])}

    class ShiftingObs:
        acquired_at = 0.
        confirmation_frames = 3
        jitter_px = {1: 0.2, 2: 0.2, 3: 0.2}

        def observe(self, wanted, *, floor, health, **_):
            arm = health()
            plant.now = max(floor + .06, plant.now)
            self.acquired_at = plant.now
            if len(wanted) == 3:
                return initial_points
            # At PLACED (reach=-19098 = -60mm), ring appears shifted +300px in y (+60mm radial) plus +15px (+3mm) drift
            pos = next(iter(wanted))
            return {pos: initial_points[pos] + np.array([10., 315.])}

    trial = RingTrial(plant, tmp_path, calibration, ShiftingObs(), lower=False,
                      real_tray=True, place_z_cdeg=-127800, reload_after_place=True,
                      reobserve_between_places=True,
                      clock=lambda: plant.now, sleep=plant.sleep)
    result = trial.run([2, 3, 1], 9999)
    assert result['positions'][0]['reobserved_before_place'] is False
    assert result['positions'][1]['reobserved_before_place'] is True
    assert result['positions'][2]['reobserved_before_place'] is True
    # Reload align poses must match the exact updated place poses for every position
    place_poses = {c[1]: (c[3], c[4]) for c in plant.calls if c[0] == 'tray_place'}
    reload_aligns = [(c[3], c[4]) for c in plant.calls if c[0] == 'align' and c[1] == 103]
    assert reload_aligns == [place_poses[2], place_poses[3], place_poses[1]]
    run_csv = tmp_path / 'ring_coordinates.csv'
    history_csv = tmp_path.parent / 'ring_coordinates_history.csv'
    assert run_csv.is_file() and history_csv.is_file()
    lines = run_csv.read_text(encoding='utf-8').strip().splitlines()
    assert len(lines) == 4 and lines[0].startswith('timestamp,run_dir,order,mode,position,')
