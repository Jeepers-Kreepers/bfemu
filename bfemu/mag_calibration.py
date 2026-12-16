"""MSP_RAW_IMU magnetometer stimulus for the Configurator's guided calibration."""
from __future__ import annotations

import math
import threading

ZONE_COUNT = 20
FIELD_STRENGTH = 500


def _normalize(vector):
    length = math.sqrt(sum(value * value for value in vector))
    if length <= 1e-12:
        raise ValueError("нулевой вектор магнитного поля")
    return tuple(value / length for value in vector)


def _zone_centers():
    # 20 uniform directions: face normals of a regular icosahedron.
    phi = (1 + math.sqrt(5)) / 2
    vertices = (
        (0, 1, phi), (0, -1, phi), (0, 1, -phi), (0, -1, -phi),
        (1, phi, 0), (-1, phi, 0), (1, -phi, 0), (-1, -phi, 0),
        (phi, 0, 1), (phi, 0, -1), (-phi, 0, 1), (-phi, 0, -1),
    )
    edge_sq = min(sum((a-b)**2 for a,b in zip(vertices[i],vertices[j]))
                  for i in range(12) for j in range(i+1,12))
    centers = []
    for i in range(12):
        for j in range(i+1,12):
            if abs(sum((a-b)**2 for a,b in zip(vertices[i],vertices[j]))-edge_sq)>1e-9:
                continue
            for k in range(j+1,12):
                if all(abs(sum((a-b)**2 for a,b in zip(vertices[a],vertices[b]))-edge_sq)<1e-9
                       for a,b in ((i,k),(j,k))):
                    centers.append(_normalize(tuple(vertices[i][axis]+vertices[j][axis]+vertices[k][axis]
                                                    for axis in range(3))))
    if len(centers) != ZONE_COUNT:
        raise RuntimeError("не удалось создать 20 направлений калибровки")
    return tuple(centers)


ZONE_CENTERS = _zone_centers()
ZONE_READINGS = tuple(tuple(round(value * FIELD_STRENGTH) for value in direction)
                      for direction in ZONE_CENTERS)


def _ensure_session(fc):
    lock = getattr(fc, "mag_calibration_lock", None)
    if lock is None:
        lock = threading.RLock()
        fc.mag_calibration_lock = lock
        fc.mag_calibration_active_zone = None
        fc.mag_calibration_covered_zones = set()
        fc.mag_calibration_zone_samples = [0] * ZONE_COUNT
    return lock


def select_zone(fc, zone):
    if isinstance(zone, bool) or not isinstance(zone, int) or not 0 <= zone < ZONE_COUNT:
        raise ValueError("номер зоны должен быть от 1 до 20")
    if fc.sensor_config.get("mag_hardware", 1) == 1:
        raise ValueError("магнитометр отключён: включите его в Sensors")
    with _ensure_session(fc):
        fc.mag_calibration_active_zone = zone
    return session_state(fc)


def fc_attitude(fc):
    """Return an orientation whose nose direction matches the selected coverage cell.

    The Configurator calculates guided 20-zone coverage from MSP_ATTITUDE (pitch/heading),
    not from magnetometer-vector directions alone.
    """
    lock = _ensure_session(fc)
    with lock:
        zone = fc.mag_calibration_active_zone
    if zone is None:
        return (0.0, 0.0, 0.0)
    x, y, z = ZONE_CENTERS[zone]
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, z))))
    heading = math.degrees(math.atan2(y, x)) % 360.0
    return (0.0, pitch, heading)


def fc_mag_reading(fc):
    """Return a requested zone vector while the Configurator polls MSP_RAW_IMU."""
    lock = _ensure_session(fc)
    with lock:
        zone = fc.mag_calibration_active_zone
        if zone is None or fc.sensor_config.get("mag_hardware", 1) == 1:
            return None
        fc.mag_calibration_zone_samples[zone] += 1
        fc.mag_calibration_covered_zones.add(zone)
        return ZONE_READINGS[zone]


def reset(fc):
    with _ensure_session(fc):
        fc.mag_calibration_active_zone = None
        fc.mag_calibration_covered_zones.clear()
        fc.mag_calibration_zone_samples[:] = [0] * ZONE_COUNT
    return session_state(fc)


def session_state(fc):
    lock = _ensure_session(fc)
    with lock:
        active = fc.mag_calibration_active_zone
        covered = set(fc.mag_calibration_covered_zones)
        counts = list(fc.mag_calibration_zone_samples)
    return {
        "active_zone": active,
        "covered": len(covered),
        "sample_count": sum(counts),
        "ready": len(covered) == ZONE_COUNT,
        "zones": [{"id": i, "covered": i in covered, "count": counts[i], "active": i == active,
                   "reading": list(ZONE_READINGS[i])} for i in range(ZONE_COUNT)],
    }
