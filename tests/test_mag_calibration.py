import math
import struct

import pytest

from bfemu.fc_constants import MSP_ACC_CALIBRATION, MSP_ATTITUDE
from bfemu.mag_calibration import (
    ZONE_COUNT, ZONE_CENTERS, ZONE_READINGS, fc_attitude, fc_mag_reading, reset, select_zone,
)


class FakeFC:
    sensor_config = {"mag_hardware": 0}


def test_twenty_unique_buttons_have_distinct_field_vectors():
    assert len(ZONE_CENTERS) == ZONE_COUNT == 20
    assert len(set(ZONE_READINGS)) == 20
    assert all(450 <= sum(v * v for v in row) ** 0.5 <= 550 for row in ZONE_READINGS)


def test_each_zone_changes_msp_attitude_direction_for_configurator_coverage():
    fc = FakeFC()
    vectors = []
    for zone in range(ZONE_COUNT):
        select_zone(fc, zone)
        _, pitch, heading = fc_attitude(fc)
        pitch, heading = math.radians(pitch), math.radians(heading)
        vectors.append((math.cos(pitch) * math.cos(heading),
                        math.cos(pitch) * math.sin(heading), math.sin(pitch)))
    assert len({tuple(round(axis, 5) for axis in v) for v in vectors}) == 20
    assert vectors == pytest.approx(ZONE_CENTERS, abs=1e-9)


def test_zone_is_counted_only_when_fc_serves_msp_magnetometer_sample():
    fc = FakeFC()
    selected = select_zone(fc, 7)
    assert selected["active_zone"] == 7
    assert selected["covered"] == 0
    assert fc_mag_reading(fc) == ZONE_READINGS[7]
    state = select_zone(fc, 7)
    assert state["covered"] == 1
    assert state["zones"][7]["count"] == 1


def test_zone_requires_three_msp_samples_before_advancing():
    fc = FakeFC()
    select_zone(fc, 0)
    fc_mag_reading(fc)
    fc_mag_reading(fc)
    assert select_zone(fc, 0)["covered"] == 0
    with pytest.raises(ValueError, match="ещё 1 запрос"):
        select_zone(fc, 1)
    fc_mag_reading(fc)
    assert select_zone(fc, 1)["covered"] == 1


def test_select_rejects_invalid_zone_or_missing_sensor():
    fc = FakeFC()
    with pytest.raises(ValueError):
        select_zone(fc, 20)
    fc.sensor_config["mag_hardware"] = 1
    with pytest.raises(ValueError):
        select_zone(fc, 0)


def test_acc_calibration_releases_synthetic_mag_attitude_and_returns_model_to_level(fc):
    from bfemu.mag_calibration import session_state

    select_zone(fc, 1)
    for _ in range(3):
        fc_mag_reading(fc)
    assert fc_attitude(fc)[1] != 0
    fc.handle(MSP_ACC_CALIBRATION, b"", 1)
    assert fc_attitude(fc) == (0.0, 0.0, 0.0)
    assert session_state(fc)["covered"] == 1
    assert struct.unpack("<3h", fc.handle(MSP_ATTITUDE, b"", 1)) == (0, 0, 0)


def test_reset_clears_zone_progress():
    fc = FakeFC()
    select_zone(fc, 2)
    fc_mag_reading(fc)
    state = reset(fc)
    assert state["covered"] == 0
    assert state["active_zone"] is None
