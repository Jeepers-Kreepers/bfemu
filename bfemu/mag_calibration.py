"""Виртуальная 20-зонная калибровка магнитометра для локального веб-интерфейса.

Это стендовый процесс: страница меняет позу виртуальной платы и берёт MSP-подобные
измерения. Она не калибрует физический датчик и не утверждает, что виртуальный FC
содержит реальные измерения поля.
"""
from __future__ import annotations

import math
import threading
from typing import Iterable

ZONE_COUNT = 20
EARTH_FIELD = (300.0, -120.0, 410.0)
HARD_IRON_BIAS = (36.0, -24.0, 18.0)


def _normalize(vector: tuple[float, float, float]) -> tuple[float, float, float]:
    length = math.sqrt(sum(value * value for value in vector))
    if length <= 1e-12:
        raise ValueError("нулевой вектор направления")
    return tuple(value / length for value in vector)


def _icosahedron_face_centers() -> tuple[tuple[float, float, float], ...]:
    phi = (1 + math.sqrt(5)) / 2
    vertices = (
        (0, 1, phi), (0, -1, phi), (0, 1, -phi), (0, -1, -phi),
        (1, phi, 0), (-1, phi, 0), (1, -phi, 0), (-1, -phi, 0),
        (phi, 0, 1), (phi, 0, -1), (-phi, 0, 1), (-phi, 0, -1),
    )
    edge_sq = min(
        sum((a - b) ** 2 for a, b in zip(vertices[i], vertices[j], strict=True))
        for i in range(len(vertices)) for j in range(i + 1, len(vertices))
    )
    centers = []
    for i in range(len(vertices)):
        for j in range(i + 1, len(vertices)):
            if abs(sum((a - b) ** 2 for a, b in zip(vertices[i], vertices[j], strict=True)) - edge_sq) > 1e-9:
                continue
            for k in range(j + 1, len(vertices)):
                if all(abs(sum((a - b) ** 2 for a, b in zip(vertices[a], vertices[b], strict=True)) - edge_sq) < 1e-9
                       for a, b in ((i, k), (j, k))):
                    center = tuple(vertices[i][axis] + vertices[j][axis] + vertices[k][axis] for axis in range(3))
                    centers.append(_normalize(center))
    if len(centers) != ZONE_COUNT:
        raise RuntimeError(f"ожидалось 20 граней икосаэдра, получено {len(centers)}")
    return tuple(centers)


ZONE_CENTERS = _icosahedron_face_centers()


def pose_direction(pose: dict[str, float]) -> tuple[float, float, float]:
    """Направление верхней оси виртуального аппарата в мировой системе координат."""
    roll = math.radians(pose["roll"])
    pitch = math.radians(pose["pitch"])
    return _normalize((-math.sin(pitch), math.sin(roll) * math.cos(pitch), math.cos(roll) * math.cos(pitch)))


def zone_for_pose(pose: dict[str, float]) -> int:
    direction = pose_direction(pose)
    return max(range(ZONE_COUNT), key=lambda index: sum(a * b for a, b in zip(direction, ZONE_CENTERS[index], strict=True)))


def pose_for_zone(index: int) -> dict[str, float]:
    if type(index) is not int or not 0 <= index < ZONE_COUNT:
        raise ValueError("номер зоны вне диапазона 0–19")
    x, y, z = ZONE_CENTERS[index]
    return {
        "roll": math.degrees(math.atan2(y, z)),
        "pitch": math.degrees(math.asin(max(-1.0, min(1.0, -x)))),
        "yaw": (index * 137.507764) % 360.0,
    }


def raw_field(pose: dict[str, float]) -> tuple[float, float, float]:
    """Поле в осях датчика: повёрнутый вектор поля плюс известное смещение виртуального стенда."""
    roll, pitch, yaw = (math.radians(pose[key]) for key in ("roll", "pitch", "yaw"))
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    # R = Rz(yaw) * Ry(pitch) * Rx(roll), raw sensor axes use R^T * world field.
    rotation = (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )
    body = tuple(sum(rotation[row][col] * EARTH_FIELD[row] for row in range(3)) for col in range(3))
    return tuple(body[i] + HARD_IRON_BIAS[i] for i in range(3))


def _solve_linear(matrix: list[list[float]], vector: list[float]) -> list[float]:
    n = len(vector)
    augmented = [row[:] + [vector[i]] for i, row in enumerate(matrix)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda row: abs(augmented[row][col]))
        if abs(augmented[pivot][col]) < 1e-10:
            raise ValueError("пробы не охватывают трёхмерное пространство; заполните больше зон")
        augmented[col], augmented[pivot] = augmented[pivot], augmented[col]
        scale = augmented[col][col]
        augmented[col] = [value / scale for value in augmented[col]]
        for row in range(n):
            if row == col:
                continue
            factor = augmented[row][col]
            augmented[row] = [a - factor * b for a, b in zip(augmented[row], augmented[col], strict=True)]
    return [augmented[i][-1] for i in range(n)]


def fit_sphere(samples: Iterable[tuple[float, float, float]]) -> dict[str, float | tuple[float, float, float]]:
    points = list(samples)
    if len(points) < ZONE_COUNT:
        raise ValueError("нужно не менее 20 проб — по одной в каждой зоне")
    rows = [(x, y, z, 1.0) for x, y, z in points]
    normal = [[sum(row[i] * row[j] for row in rows) for j in range(4)] for i in range(4)]
    rhs = [sum(row[i] * sum(v * v for v in point) for row, point in zip(rows, points, strict=True))
           for i in range(4)]
    solution = _solve_linear(normal, rhs)
    center = tuple(value / 2 for value in solution[:3])
    radius_sq = solution[3] + sum(value * value for value in center)
    if radius_sq <= 0 or not math.isfinite(radius_sq):
        raise ValueError("сферическая аппроксимация проб не сошлась")
    radius = math.sqrt(radius_sq)
    residual = math.sqrt(sum((math.dist(point, center) - radius) ** 2 for point in points) / len(points))
    if not all(math.isfinite(value) for value in (*center, radius, residual)):
        raise ValueError("расчёт калибровки дал некорректные значения")
    return {"offsets": center, "radius": radius, "residual": residual}


def _ensure_session(fc) -> threading.RLock:
    lock = getattr(fc, "mag_calibration_lock", None)
    if lock is None:
        lock = threading.RLock()
        fc.mag_calibration_lock = lock
        fc.mag_calibration_pose = {"roll": 0.0, "pitch": 0.0, "yaw": 0.0}
        fc.mag_calibration_samples = []
    return lock


def reset(fc) -> None:
    with _ensure_session(fc):
        fc.mag_calibration_samples = []


def set_pose(fc, pose: dict) -> dict:
    if not isinstance(pose, dict) or set(pose) != {"roll", "pitch", "yaw"}:
        raise ValueError("ожидаются roll, pitch и yaw")
    values = {}
    bounds = {"roll": (-180, 180), "pitch": (-90, 90), "yaw": (0, 359.9)}
    for name, (low, high) in bounds.items():
        value = pose[name]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f"{name}: ожидается конечное число")
        if not low <= value <= high:
            raise ValueError(f"{name}: допустимый диапазон {low}…{high}°")
        values[name] = float(value)
    with _ensure_session(fc):
        fc.mag_calibration_pose = values
    return session_state(fc)


def _offsets(fc) -> tuple[float, float, float]:
    value = fc.settings.get("mag_calibration", [0, 0, 0])
    if not isinstance(value, list) or len(value) != 3:
        return (0.0, 0.0, 0.0)
    return tuple(float(component) for component in value)


def sample(fc, pose: dict | None = None) -> dict:
    lock = _ensure_session(fc)
    with lock:
        if pose is not None:
            set_pose(fc, pose)
        if fc.sensor_config.get("mag_hardware", 1) == 1:
            raise ValueError("включите магнитометр на вкладке Sensors")
        active_pose = dict(fc.mag_calibration_pose)
        zone = zone_for_pose(active_pose)
        current_offsets = _offsets(fc)
        # MSP_RAW_IMU уже вычитает применённые offsets. Прибавляем их обратно, как полный
        # мастер Configurator делает перед подбором смещения по облаку измерений.
        calibrated = raw_field(active_pose)
        point = tuple(calibrated[i] - current_offsets[i] for i in range(3))
        fc.mag_calibration_samples.append({"zone": zone, "pose": active_pose, "point": point})
        if len(fc.mag_calibration_samples) > 2000:
            fc.mag_calibration_samples = fc.mag_calibration_samples[-2000:]
    return session_state(fc)


def add_readings(fc, readings: list) -> dict:
    """Добавить введённые пользователем произвольные тройки X,Y,Z."""
    if not isinstance(readings, list) or not readings or len(readings) > 2000:
        raise ValueError("введите от 1 до 2000 наборов X,Y,Z")
    points = []
    for row_no, row in enumerate(readings, 1):
        if not isinstance(row, (list, tuple)) or len(row) != 3:
            raise ValueError(f"строка {row_no}: нужны ровно три значения X,Y,Z")
        values = []
        for value in row:
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f"строка {row_no}: значения должны быть конечными числами")
            if abs(value) > 32767:
                raise ValueError(f"строка {row_no}: каждое значение должно быть в диапазоне ±32767")
            values.append(float(value))
        points.append(tuple(values))
    estimated_center = (0.0, 0.0, 0.0)
    if len(points) >= 4:
        try:
            estimated_center = fit_sphere(points)["offsets"]
        except ValueError:
            pass
    field_zone_centers = tuple(
        _normalize(tuple(raw_field(pose_for_zone(index))[axis] - HARD_IRON_BIAS[axis] for axis in range(3)))
        for index in range(ZONE_COUNT)
    )
    normalized = []
    for point in points:
        direction = _normalize(tuple(point[i] - estimated_center[i] for i in range(3)))
        zone = max(range(ZONE_COUNT), key=lambda index: sum(a * b for a, b in zip(direction, field_zone_centers[index], strict=True)))
        normalized.append({"zone": zone, "pose": None, "point": point})
    with _ensure_session(fc):
        fc.mag_calibration_samples.extend(normalized)
        fc.mag_calibration_samples = fc.mag_calibration_samples[-2000:]
    return session_state(fc)


def sample_next_zone(fc) -> dict:
    lock = _ensure_session(fc)
    with lock:
        covered = {row["zone"] for row in fc.mag_calibration_samples}
        next_zone = next((index for index in range(ZONE_COUNT) if index not in covered), None)
        if next_zone is None:
            return session_state(fc)
        pose = pose_for_zone(next_zone)
        return sample(fc, pose)


def session_state(fc) -> dict:
    lock = _ensure_session(fc)
    with lock:
        pose = dict(fc.mag_calibration_pose)
        samples = list(fc.mag_calibration_samples)
    counts = [0] * ZONE_COUNT
    for row in samples:
        counts[row["zone"]] += 1
    offsets = _offsets(fc)
    live = raw_field(pose)
    return {
        "pose": pose,
        "zone": zone_for_pose(pose),
        "zones": [{"id": index, "center": ZONE_CENTERS[index], "count": counts[index], "covered": counts[index] > 0}
                  for index in range(ZONE_COUNT)],
        "covered": sum(count > 0 for count in counts),
        "sample_count": len(samples),
        "live": [round(value - offsets[i], 2) for i, value in enumerate(live)],
        "offsets": list(offsets),
        "ready": all(count > 0 for count in counts),
    }


def apply(fc) -> dict:
    lock = _ensure_session(fc)
    with lock:
        samples = list(fc.mag_calibration_samples)
    counts = {row["zone"] for row in samples}
    if len(counts) != ZONE_COUNT:
        missing = ", ".join(str(index + 1) for index in range(ZONE_COUNT) if index not in counts)
        raise ValueError(f"пока покрыто {len(counts)}/20 зон; нет зон: {missing}")
    fitted = fit_sphere(row["point"] for row in samples)
    offsets = tuple(int(round(value)) for value in fitted["offsets"])
    if any(value < -32768 or value > 32767 for value in offsets):
        raise ValueError("рассчитанные смещения вне диапазона int16")
    command = "set mag_calibration = " + ",".join(str(value) for value in offsets)
    output = fc.cli_execute(command)
    if "INVALID VALUE" in output or fc.settings.get("mag_calibration") != list(offsets):
        raise ValueError("FC отклонил рассчитанные смещения магнитометра")
    saved = fc.save_to_eeprom()
    result = session_state(fc)
    result.update({"applied_offsets": list(offsets), "radius": round(float(fitted["radius"]), 2),
                   "fit_residual": round(float(fitted["residual"]), 3), "saved": bool(saved)})
    return result
