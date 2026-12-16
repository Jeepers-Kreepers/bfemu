import pytest

from bfemu.mag_calibration import (
    ZONE_COUNT, ZONE_CENTERS, fit_sphere, pose_for_zone, raw_field, zone_for_pose,
)


def test_twenty_zone_poses_are_distinct_and_round_trip():
    assert len(ZONE_CENTERS) == ZONE_COUNT == 20
    assert [zone_for_pose(pose_for_zone(i)) for i in range(20)] == list(range(20))


def test_sphere_fit_recovers_virtual_hard_iron_bias():
    fit = fit_sphere(raw_field(pose_for_zone(i)) for i in range(20))
    assert fit["offsets"] == pytest.approx((36, -24, 18), abs=1e-8)
    assert fit["residual"] < 1e-8


def test_sphere_fit_requires_three_dimensional_data():
    with pytest.raises(ValueError):
        fit_sphere([(0, 0, 1)] * 20)


def test_zone_index_is_validated():
    with pytest.raises(ValueError):
        pose_for_zone(20)
