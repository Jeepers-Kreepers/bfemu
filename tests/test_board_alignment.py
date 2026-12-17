import struct
import time

from bfemu.board_alignment import DURATION, STAGES, imu_override, start
from bfemu.fc_constants import MSP_BOARD_ALIGNMENT_CONFIG, MSP_RAW_IMU, MSP_SET_BOARD_ALIGNMENT_CONFIG


def test_virtual_auto_detect_feeds_configurator_imu_stream(fc):
    state = start(fc)
    assert state["running"]
    flat = fc.handle(MSP_RAW_IMU, b"", 1)
    assert len(flat) == 18
    assert struct.unpack_from("<3h", flat) == (0, 0, 2048)
    fc.board_alignment_started = time.monotonic() - 3.1
    pitch = fc.handle(MSP_RAW_IMU, b"", 1)
    assert struct.unpack_from("<3h", pitch) == (-1448, 0, 1448)
    assert fc.board_alignment_raw_requests == 2


def test_gesture_windows_overlap_configurator_capture_and_confirmation_windows():
    starts = {}
    elapsed = 0.0
    for name, duration, _accel, _gyro in STAGES:
        starts[name] = (elapsed, elapsed + duration)
        elapsed += duration
    expected = {
        "flat": (0.0, 2.6),
        "pitch_down": (2.55, 3.85),
        "return_level_1": (3.85, 5.15),
        "roll_right": (5.15, 6.45),
        "return_level_2": (6.45, 7.75),
        "yaw_clockwise": (7.75, 10.75),
        "return_level_3": (10.75, 12.75),
    }
    for name, (expected_start, expected_end) in expected.items():
        actual_start, actual_end = starts[name]
        assert actual_start <= expected_start + 0.1
        assert actual_end >= expected_end - 0.1


def test_yaw_impulse_is_long_enough_to_cross_configurator_detection_threshold():
    index = next(i for i, stage in enumerate(STAGES) if stage[0] == "yaw_clockwise")
    preceding = sum(stage[1] for stage in STAGES[:index])
    name, duration, _accel, gyro = STAGES[index]
    assert name == "yaw_clockwise"
    integrated_degrees = abs(gyro[2]) * duration / 20  # MSP poll interval 50 ms; Configurator integrates raw units.
    assert integrated_degrees > 25
    assert preceding < DURATION
    assert duration >= 1.5


def test_set_board_alignment_from_configurator_is_persisted_and_read_back(fc):
    angles = (45, -90, 180)
    payload = struct.pack("<3h", *angles)
    fc.handle(MSP_SET_BOARD_ALIGNMENT_CONFIG, payload, 1)
    assert [fc.settings[key] for key in ("align_board_roll", "align_board_pitch", "align_board_yaw")] == list(angles)
    assert fc.handle(MSP_BOARD_ALIGNMENT_CONFIG, b"", 1) == payload
