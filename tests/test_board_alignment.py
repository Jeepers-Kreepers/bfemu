import struct
import time

from bfemu.board_alignment import LEVEL, PITCH, ROLL, YAW, TILT_PULSE_SECONDS, YAW_PULSE_SECONDS, imu_override, select_step, state, stop
from bfemu.fc_constants import MSP_BOARD_ALIGNMENT_CONFIG, MSP_RAW_IMU, MSP_SET_BOARD_ALIGNMENT_CONFIG


def test_four_discrete_steps_feed_configurator_imu(fc):
    assert state(fc)["step"] is None
    expected = {
        LEVEL: ((0, 0, 2048), (0, 0, 0)),
        PITCH: ((-1448, 0, 1448), (0, 0, 0)),
        ROLL: ((0, 1448, 1448), (0, 0, 0)),
    }
    for step, (accel, gyro) in expected.items():
        assert select_step(fc, step)["step"] == step
        response = fc.handle(MSP_RAW_IMU, b"", 1)
        assert struct.unpack_from("<3h", response) == accel
        assert struct.unpack_from("<3h", response, 6) == gyro
        assert state(fc)["requests"][step] == 1


def test_pitch_and_roll_buttons_auto_return_to_level_after_capture_window(fc):
    for step, tilted in ((PITCH, (-1448, 0, 1448)), (ROLL, (0, 1448, 1448))):
        select_step(fc, step)
        assert imu_override(fc)[0] == tilted
        fc.board_alignment_step_started = time.monotonic() - TILT_PULSE_SECONDS - 0.1
        assert imu_override(fc) == ((0, 0, 2048), (0, 0, 0))
        assert state(fc)["gesture_done"]


def test_yaw_button_integrates_rotation_then_keeps_gravity_level(fc):
    select_step(fc, YAW)
    accel, gyro = imu_override(fc)
    assert accel == (0, 0, 2048)
    assert gyro == (0, 0, -400)
    fc.board_alignment_step_started = time.monotonic() - YAW_PULSE_SECONDS - 0.1
    accel, gyro = imu_override(fc)
    assert accel == (0, 0, 2048)
    assert gyro == (0, 0, 0)
    assert state(fc)["gesture_done"]


def test_step_remains_selected_until_next_button_and_stop_disables_override(fc):
    select_step(fc, PITCH)
    assert imu_override(fc)[0] == (-1448, 0, 1448)
    select_step(fc, LEVEL)
    assert imu_override(fc)[0] == (0, 0, 2048)
    assert not stop(fc)["running"]
    assert imu_override(fc) is None


def test_set_board_alignment_from_configurator_is_persisted_and_read_back(fc):
    angles = (45, -90, 180)
    payload = struct.pack("<3h", *angles)
    fc.handle(MSP_SET_BOARD_ALIGNMENT_CONFIG, payload, 1)
    assert [fc.settings[key] for key in ("align_board_roll", "align_board_pitch", "align_board_yaw")] == list(angles)
    assert fc.handle(MSP_BOARD_ALIGNMENT_CONFIG, b"", 1) == payload
