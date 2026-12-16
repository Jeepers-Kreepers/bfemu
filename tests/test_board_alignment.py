import struct
import time

from bfemu.board_alignment import imu_override, start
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


def test_set_board_alignment_from_configurator_is_persisted_and_read_back(fc):
    angles = (45, -90, 180)
    payload = struct.pack("<3h", *angles)
    fc.handle(MSP_SET_BOARD_ALIGNMENT_CONFIG, payload, 1)
    assert [fc.settings[key] for key in ("align_board_roll", "align_board_pitch", "align_board_yaw")] == list(angles)
    assert fc.handle(MSP_BOARD_ALIGNMENT_CONFIG, b"", 1) == payload
