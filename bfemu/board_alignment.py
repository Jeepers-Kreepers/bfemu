"""Timed virtual IMU gestures for Betaflight Configurator's board-alignment wizard.

Start the stream from the bfemu Sensors page after pressing Start in Configurator.
The normal MSP_RAW_IMU polling path then sees level, nose-down, roll-right and yaw
samples; Configurator performs its own detection and writes its normal MSP setting.
"""
from __future__ import annotations

import threading
import time

STAGES = (
    # Durations mirror the Configurator wizard: flat settling, then short static
    # tilt windows with level returns. The previous long stages delivered the yaw
    # impulse only after the wizard had already reached its yaw step.
    ("flat", 2.5, (0, 0, 2048), (0, 0, 0)),
    ("pitch_down", 0.9, (-1448, 0, 1448), (0, 0, 0)),
    ("return_level_1", 0.9, (0, 0, 2048), (0, 0, 0)),
    ("roll_right", 0.9, (0, 1448, 1448), (0, 0, 0)),
    ("return_level_2", 0.9, (0, 0, 2048), (0, 0, 0)),
    ("yaw_clockwise", 3.0, (0, 0, 2048), (0, 0, -400)),
    ("return_level_3", 1.0, (0, 0, 2048), (0, 0, 0)),
)
DURATION = sum(stage[1] for stage in STAGES)


def _lock(fc):
    lock = getattr(fc, "board_alignment_lock", None)
    if lock is None:
        lock = threading.RLock()
        fc.board_alignment_lock = lock
        fc.board_alignment_started = None
        fc.board_alignment_raw_requests = 0
    return lock


def start(fc):
    if fc.sensor_config.get("acc_hardware", 1) == 1:
        raise ValueError("включите акселерометр во вкладке Sensors")
    with _lock(fc):
        fc.board_alignment_started = time.monotonic()
        fc.board_alignment_raw_requests = 0
    return state(fc)


def stop(fc):
    with _lock(fc):
        fc.board_alignment_started = None
    return state(fc)


def imu_override(fc):
    """Called from MSP_RAW_IMU. Return (accel, gyro) for this timed gesture, or None."""
    with _lock(fc):
        started = fc.board_alignment_started
        if started is None:
            return None
        elapsed = time.monotonic() - started
        if elapsed >= DURATION:
            fc.board_alignment_started = None
            return None
        fc.board_alignment_raw_requests += 1
        for name, duration, accel, gyro in STAGES:
            if elapsed < duration:
                return accel, gyro
            elapsed -= duration
    return None


def state(fc):
    with _lock(fc):
        started = fc.board_alignment_started
        requests = fc.board_alignment_raw_requests
    if started is None:
        return {"running": False, "stage": None, "stage_index": None,
                "stage_count": len(STAGES), "progress": 100 if requests else 0,
                "requests": requests, "remaining": 0,
                "alignment": [fc.settings.get(key, 0) for key in
                              ("align_board_roll", "align_board_pitch", "align_board_yaw")]}
    elapsed = max(0.0, time.monotonic() - started)
    remaining = max(0.0, DURATION - elapsed)
    cursor = 0.0
    stage_index = len(STAGES) - 1
    stage_name = STAGES[-1][0]
    for index, (name, duration, _, _) in enumerate(STAGES):
        if elapsed < cursor + duration:
            stage_index, stage_name = index, name
            break
        cursor += duration
    return {"running": True, "stage": stage_name, "stage_index": stage_index,
            "stage_count": len(STAGES), "progress": min(100, round(elapsed / DURATION * 100)),
            "requests": requests, "remaining": round(remaining, 1),
            "alignment": [fc.settings.get(key, 0) for key in
                          ("align_board_roll", "align_board_pitch", "align_board_yaw")]}
