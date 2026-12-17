"""Discrete virtual IMU poses for Betaflight Configurator board-alignment wizard."""
from __future__ import annotations

import threading
import time

LEVEL = "level"
PITCH = "pitch_down"
ROLL = "roll_right"
YAW = "yaw_clockwise"
STEPS = (LEVEL, PITCH, ROLL, YAW)
YAW_PULSE_SECONDS = 2.0
TILT_PULSE_SECONDS = 2.0


# Accelerometer counts at 1 g ~= 2048. Tilt gestures are exactly 45 degrees.
_POSES = {
    LEVEL: ((0, 0, 2048), (0, 0, 0)),
    PITCH: ((-1448, 0, 1448), (0, 0, 0)),
    ROLL: ((0, 1448, 1448), (0, 0, 0)),
    YAW: ((0, 0, 2048), (0, 0, -400)),
}


def _lock(fc):
    lock = getattr(fc, "board_alignment_lock", None)
    if lock is None:
        lock = threading.RLock()
        fc.board_alignment_lock = lock
        fc.board_alignment_step = None
        fc.board_alignment_step_started = None
        fc.board_alignment_requests = {step: 0 for step in STEPS}
    return lock


def select_step(fc, step):
    if step not in STEPS:
        raise ValueError("выберите один из шагов: горизонт, Pitch, Roll или Yaw")
    if fc.sensor_config.get("acc_hardware", 1) == 1:
        raise ValueError("включите акселерометр во вкладке Sensors")
    with _lock(fc):
        fc.board_alignment_step = step
        fc.board_alignment_step_started = time.monotonic()
    return state(fc)


def stop(fc):
    with _lock(fc):
        fc.board_alignment_step = None
        fc.board_alignment_step_started = None
    return state(fc)


def imu_override(fc):
    """Supply the currently selected static pose during Configurator MSP_RAW_IMU polls."""
    with _lock(fc):
        step = fc.board_alignment_step
        started = fc.board_alignment_step_started
        if step is None:
            return None
        fc.board_alignment_requests[step] += 1
        accel, gyro = _POSES[step]
        elapsed = time.monotonic() - started
        if step in (PITCH, ROLL) and elapsed >= TILT_PULSE_SECONDS:
            # A discrete Pitch/Roll click is a complete gesture: after enough IMU
            # samples for Configurator to capture it, return to level automatically.
            accel, gyro = _POSES[LEVEL]
        elif step == YAW and elapsed >= YAW_PULSE_SECONDS:
            # End the rotation after a sufficiently large integrated yaw angle;
            # leave gravity level while Configurator waits for the final settle.
            gyro = (0, 0, 0)
        return accel, gyro


def state(fc):
    with _lock(fc):
        step = fc.board_alignment_step
        started = fc.board_alignment_step_started
        requests = dict(fc.board_alignment_requests)
    elapsed = 0.0 if started is None else max(0.0, time.monotonic() - started)
    pulse_duration = TILT_PULSE_SECONDS if step in (PITCH, ROLL) else YAW_PULSE_SECONDS
    pulse_done = step in (PITCH, ROLL, YAW) and elapsed >= pulse_duration
    return {
        "running": step is not None,
        "step": step,
        "elapsed": round(elapsed, 1),
        "pulse_remaining": round(max(0.0, pulse_duration - elapsed), 1) if step in (PITCH, ROLL, YAW) else 0,
        "gesture_done": pulse_done,
        "requests": requests,
        "step_count": len(STEPS),
        "alignment": [fc.settings.get(key, 0) for key in
                      ("align_board_roll", "align_board_pitch", "align_board_yaw")],
    }
