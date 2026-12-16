import pytest

from bfemu.mag_calibration import (
    ZONE_COUNT, ZONE_CENTERS, ZONE_READINGS, fc_mag_reading, reset, select_zone,
)


class FakeFC:
    sensor_config = {"mag_hardware": 0}


def test_twenty_unique_buttons_have_distinct_field_vectors():
    assert len(ZONE_CENTERS) == ZONE_COUNT == 20
    assert len(set(ZONE_READINGS)) == 20
    assert all(450 <= sum(v * v for v in row) ** 0.5 <= 550 for row in ZONE_READINGS)


def test_zone_is_counted_only_when_fc_serves_msp_magnetometer_sample():
    fc = FakeFC()
    selected = select_zone(fc, 7)
    assert selected["active_zone"] == 7
    assert selected["covered"] == 0
    assert fc_mag_reading(fc) == ZONE_READINGS[7]
    state = select_zone(fc, 7)
    assert state["covered"] == 1
    assert state["zones"][7]["count"] == 1


def test_select_rejects_invalid_zone_or_missing_sensor():
    fc = FakeFC()
    with pytest.raises(ValueError):
        select_zone(fc, 20)
    fc.sensor_config["mag_hardware"] = 1
    with pytest.raises(ValueError):
        select_zone(fc, 0)


def test_reset_clears_zone_progress():
    fc = FakeFC()
    select_zone(fc, 2)
    fc_mag_reading(fc)
    state = reset(fc)
    assert state["covered"] == 0
    assert state["active_zone"] is None
