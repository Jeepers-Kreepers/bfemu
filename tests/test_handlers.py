"""Карта MSP-обработчиков и формат ключевых ответов.

Проверяется то, на чём Configurator спотыкается молча: размеры ответов, порядок бит
и отсутствие «затёртых» обработчиков (повтор ключа в словаре).
"""
from __future__ import annotations

import ast
import struct

from bfemu.fc import (MSP2_SEND_DSHOT_COMMAND, MSP2_SET_MOTOR_OUTPUT_REORDERING,
                      MSP_CALCULATE_SIMPLIFIED_DTERM, MSP_CALCULATE_SIMPLIFIED_GYRO, MSP_ANALOG,
                      MSP_BOARD_INFO, MSP_COMP_GPS, MSP_FILTER_CONFIG, MSP_GPS_SV_INFO, MSP_RAW_GPS, MSP_RC,
                      MSP_SET_FILTER_CONFIG, MSP_SET_RAW_RC, MSP_SET_RC_TUNING, MSP_STATUS, MSP_STATUS_EX, MSP_VTX_CONFIG,
                      VirtualFC)


def test_handler_map_has_no_repeated_keys(repo_root):
    """Повтор ключа в литерале словаря молча затирает первый обработчик.

    Так уже случалось: `MSP_SET_RC_TUNING` стоял дважды, и первой записью был `_h_set_echo`
    (вкладка «PID настройки» сохраняла бы рейты в никуда, поменяйся порядок строк).
    """
    tree = ast.parse((repo_root / "bfemu" / "fc.py").read_text(encoding="utf-8"))
    repeated = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef) and node.name == "_handlers":
            for dict_node in ast.walk(node):
                if isinstance(dict_node, ast.Dict):
                    keys = [ast.unparse(k) for k in dict_node.keys]
                    repeated = {k: keys.count(k) for k in set(keys) if keys.count(k) > 1}
                    break
    assert repeated == {}, f"повторяющиеся ключи в карте обработчиков: {repeated}"


def test_all_handlers_are_callable(fc):
    handlers = fc._handlers()
    assert len(handlers) > 140
    assert all(callable(h) for h in handlers.values())
    assert handlers[MSP_SET_RC_TUNING].__name__ == "_h_set_rc_tuning"
    assert handlers[MSP2_SEND_DSHOT_COMMAND].__name__ == "_h_send_dshot_command"
    assert handlers[MSP2_SET_MOTOR_OUTPUT_REORDERING].__name__ == "_h_set_motor_output_reordering"


def test_unknown_code_answers_empty_instead_of_timeout(fc):
    """Неизвестный код не игнорируется: Configurator получает пустой ответ, а не таймаут."""
    assert fc.handle(0x7FFE, b"", 1) == b""


def test_simplified_filter_calculate_is_preview_and_does_not_reenable_manual_bypass(fc):
    """Calculate endpoints return proposed filters but must not apply them to live settings."""
    fc.settings["simplified_gyro_filter"] = 1
    fc.settings["simplified_dterm_filter"] = 1
    before = {name: fc.settings[name] for name in (
        "gyro_lpf1_static_hz", "gyro_lpf2_static_hz", "gyro_lpf1_dyn_min_hz", "gyro_lpf1_dyn_max_hz",
        "dterm_lpf1_static_hz", "dterm_lpf2_static_hz", "dterm_lpf1_dyn_min_hz", "dterm_lpf1_dyn_max_hz",
    )}
    # Configurator asks for a preview with LPF1 set to zero before it persists the changes.
    # The old handler ignored these proposed filter bytes and echoed/recalculated live settings.
    proposed = bytes([1, 100]) + bytes(8) + bytes(8)
    gyro_preview = fc.handle(MSP_CALCULATE_SIMPLIFIED_GYRO, proposed, 1)
    dterm_preview = fc.handle(MSP_CALCULATE_SIMPLIFIED_DTERM, proposed, 1)

    assert len(gyro_preview) == len(dterm_preview) == 18
    assert int.from_bytes(gyro_preview[2:4], "little") == 0
    assert int.from_bytes(dterm_preview[2:4], "little") == 0
    assert {name: fc.settings[name] for name in before} == before

    # Persist the same disabled state via the Configurator's 49-byte filter-config command.
    filters = bytearray(fc.handle(MSP_FILTER_CONFIG, b"", 1))
    filters[20:22] = b"\x00\x00"       # gyro LPF1 static cutoff
    filters[29:33] = b"\x00\x00\x00\x00"  # gyro LPF1 dynamic range
    fc.handle(MSP_SET_FILTER_CONFIG, filters, 1)
    readback = fc.handle(MSP_FILTER_CONFIG, b"", 1)
    assert int.from_bytes(readback[20:22], "little") == 0
    assert int.from_bytes(readback[29:33], "little") == 0


def test_status_ex_layout(fc):
    """MSP_STATUS_EX для API 1.46 — ровно 24 байта (иначе вкладка Setup «моргает»)."""
    payload = fc.handle(MSP_STATUS_EX, b"", 1)
    assert len(payload) == 24
    # ... u8 rateProfile(14), u8 byteCount(15), u8 ARMING_DISABLE_FLAGS_COUNT, u32 флаги, u8 состояние, u16 температура
    byte_count = payload[15]
    assert byte_count == 0, "дополнительных байт флагов режимов нет"
    assert payload[16] == 26, "ARMING_DISABLE_FLAGS_COUNT прошивки 4.5.4"
    assert struct.unpack_from("<H", payload, 22)[0] == 42, "температура ядра (API 1.46+)"


def test_sensor_bits_use_msp_packing(fc):
    """Маска сенсоров пакуется как в msp.c: acc|baro|mag|gps|rangefinder|gyro, а не как в sensors.h."""
    sensors = struct.unpack_from("<H", fc.handle(MSP_STATUS, b"", 1), 4)[0]
    assert sensors & (1 << 0), "нет бита acc"
    assert sensors & (1 << 3), "нет бита GPS — Configurator не запросит MSP_RAW_GPS"
    assert sensors & (1 << 5), "нет бита gyro — в Setup появится NO_GYRO"


def test_board_info_strings_are_length_prefixed(fc):
    """Строки идут с префиксом длины (getText в Configurator), а не как C-строки."""
    payload = fc.handle(MSP_BOARD_INFO, b"", 1)
    offset = 8
    names = []
    for _ in range(3):
        length = payload[offset]
        names.append(payload[offset + 1 : offset + 1 + length].decode())
        offset += 1 + length
    assert names == ["STM32F405", "VIRTUALFC", "BFR"]
    assert payload[offset : offset + 32] == bytes(32), "подпись без USE_SIGNATURE — 32 нуля"


def test_vtx_config_is_15_bytes(fc):
    """Вкладка «Порты» ждёт полный ответ MSP_VTX_CONFIG, иначе не строит таблицу портов."""
    assert len(fc.handle(MSP_VTX_CONFIG, b"", 1)) == 15


def test_analog_is_9_bytes_and_alive(fc):
    payload = fc.handle(MSP_ANALOG, b"", 1)
    assert len(payload) == 9
    voltage = struct.unpack_from("<H", payload, 7)[0] / 100
    assert 10.0 < voltage < 26.0, f"напряжение вне разумного: {voltage} В"


def test_handler_exception_does_not_break_fc(fc):
    """Кривые данные не должны валить обработчик: ответ пустой, FC продолжает работать."""
    fc.handle(0x3012, b"\xff" * 3, 2)
    assert len(fc.handle(MSP_STATUS, b"", 1)) == 13


# --- повторное ревью, часть 4: MSP_SET_RAW_RC -------------------------------------------------
def rc_frame(*values) -> bytes:
    return struct.pack(f"<{len(values)}H", *values)


def test_set_raw_rc_needs_rx_msp_feature(fc):
    """Раньше кадр каналов «принимался», а каналы не менялись: обработчик их не разбирал.

    В прошивке msp.c под USE_RX_MSP зовёт rxMspFrameReceive(), а приёмник по MSP включается
    фичей RX_MSP — без неё кадр не должен попадать в rcChannel[].
    """
    before = list(fc.rc_channels)
    assert fc.handle(MSP_SET_RAW_RC, rc_frame(1700, 1600, 1500, 1200), 1) == b""
    assert fc.rc_channels == before, "без фичи RX_MSP каналы не меняются"
    assert "RX_MSP" not in fc.features
    assert "фича RX_MSP выключена" in fc.writes_log[-1]


def test_set_raw_rc_applies_channels_with_feature(fc):
    """С включённой фичей кадр доходит до rcChannel[]: каналы видны Configurator'у."""
    fc.cli_execute("feature RX_MSP")
    fc.handle(MSP_SET_RAW_RC, rc_frame(1700, 1600, 1500, 1200), 1)
    assert fc.rc_channels[:4] == [1700, 1600, 1500, 1200]
    assert "MSP_SET_RAW_RC" in fc.rc_source and fc.rx_link_connected
    assert struct.unpack_from("<4H", fc.handle(MSP_RC, b"", 1), 0) == (1700, 1600, 1500, 1200)


def test_set_raw_rc_rejects_oversize_and_torn_frames(fc, tmp_path):
    """Больше MAX_SUPPORTED_RC_CHANNEL_COUNT (16) и непарная длина — ошибка, а не «как вышло»."""
    messages: list[str] = []
    checked = VirtualFC(eeprom_path=tmp_path / "rc.json", log=messages.append)
    checked.cli_execute("feature RX_MSP")
    before = list(checked.rc_channels)

    checked.handle(MSP_SET_RAW_RC, rc_frame(*([1500] * 17)), 1)
    assert checked.rc_channels == before
    assert any("17 каналов" in message for message in messages), messages[-1:]

    checked.handle(MSP_SET_RAW_RC, b"\x01\x02\x03", 1)
    assert checked.rc_channels == before
    assert any("нечётная длина" in message for message in messages), messages[-1:]

    checked.handle(MSP_SET_RAW_RC, rc_frame(*([1400] * 16)), 1)
    assert checked.rc_channels == [1400] * 16, "ровно 16 каналов принимаются"


# --- повторное ревью, часть 4: GPS по фиче ----------------------------------------------------
def test_gps_answers_are_empty_without_the_feature(fc):
    """С `feature -GPS` вкладка «GPS» показывала живой фикс: MSP_RAW_GPS отдавал fix 2 и спутников.

    В прошивке модуль поднимает `gpsInit()` — только при FEATURE_GPS: без неё `gpsSol` нулевой,
    `STATE(GPS_FIX)` снят, `GPS_numCh` = 0, и датчика GPS нет в `MSP_STATUS` (часть 4 ревью).
    """
    assert fc.gps_enabled and fc.handle(MSP_RAW_GPS, b"", 1)[0] == 2, "с фичей фикс есть"
    fc.cli_execute("feature -GPS")

    raw = fc.handle(MSP_RAW_GPS, b"", 1)
    assert len(raw) == 18 and set(raw) == {0}, f"решение GPS должно быть нулевым: {list(raw)}"
    assert fc.handle(MSP_COMP_GPS, b"", 1) == bytes(5), "до дома 0 м, направление 0, обновления нет"
    assert fc.handle(MSP_GPS_SV_INFO, b"", 1) == b"\x00", "GPS_numCh = 0 — каналов нет"
    sensors = struct.unpack_from("<H", fc.handle(MSP_STATUS, b"", 1), 4)[0]
    assert not sensors & (1 << 3), "без фичи GPS бит датчика в MSP_STATUS не выставляется"

    fc.cli_execute("feature GPS")
    assert fc.handle(MSP_RAW_GPS, b"", 1)[0] == 2 and fc.gps_solution()["sats"] > 0


def test_api_147_sensor_layout_and_mag_calibration_cli(fc):
    """API 1.47 exposes the new Sensors controls and supports the calibration CLI path."""
    from bfemu.fc_constants import MSP_RAW_IMU, MSP_SENSOR_ALIGNMENT, MSP_SENSOR_CONFIG, MSP2_SENSOR_CONFIG_ACTIVE, MSP2_GYRO_SENSOR_ACTIVE, MSP2_CLI_SETTING

    assert fc.api_version == "1.47.0"
    sensor_config = fc.handle(MSP_SENSOR_CONFIG, b"", 1)
    assert len(sensor_config) == 5
    assert list(sensor_config) == [0, 0, 0, 7, 1]  # AUTO acc/baro/mag, MTF02P, MT flow
    active_sensors = fc.handle(MSP2_SENSOR_CONFIG_ACTIVE, b"", 2)
    assert len(active_sensors) == 6
    assert list(active_sensors) == [15, 14, 8, 5, 7, 1]  # BMI270/BMI270/DPS310/QMC/MTF02P/MT
    assert fc.handle(MSP2_GYRO_SENSOR_ACTIVE, b"", 2) == bytes([1, fc.DETECTED_GYRO])
    alignment = fc.handle(MSP_SENSOR_ALIGNMENT, b"", 1)
    assert len(alignment) == 10
    assert alignment[3] == 1  # gyro_enable_mask for one available virtual gyro

    # The 2026.12.2 guided flow reads and writes these three signed offsets through CLI.
    fc.cli_execute("set mag_calibration = 120,-25,400")
    assert fc.settings["mag_calibration"] == [120, -25, 400]
    assert fc.handle(MSP2_CLI_SETTING, b"mag_calibration", 2) == b"mag_calibration = 120,-25,400"

    raw_imu = fc.handle(MSP_RAW_IMU, b"", 1)
    assert len(raw_imu) == 18
    assert any(int.from_bytes(raw_imu[i:i + 2], "little", signed=True) for i in (12, 14, 16))
    # Guided calibration is performed in the 2026.12.2 Configurator: it samples MSP_RAW_IMU,
    # computes offsets client-side, then writes them through CLI. A static FC cannot fake coverage.
