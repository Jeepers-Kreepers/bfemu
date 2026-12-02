"""Проверка реального отчёта в браузере; внешние бинарники не являются зависимостью проекта."""
import json
import os
from pathlib import Path
import shutil
import socket
import subprocess
import threading

import pytest

from bfemu.server import HttpMonitor
from bfemu.sitl_pair import analyze
from bfemu.sitl_pair_report import render, technical_content


@pytest.mark.skipif(not (os.getenv('BFEMU_BROWSER_MODULE') and os.getenv('BFEMU_BROWSER_EXECUTABLE')
                        and shutil.which('node')), reason='Нужны Chromium и puppeteer-core')
@pytest.mark.parametrize('archive', ['sitl-ground-air-step-v1', 'sitl-ground-air-gust-v1'])
def test_complete_report_in_browser(fc, tmp_path, archive):
    root = Path(__file__).resolve().parent.parent
    result = analyze(root/'docs/research'/archive)
    payload = {'status': result['status'], 'html': render(result, include_technical=False),
               'technical_html': technical_content(result)}
    report = tmp_path/'report.json'
    report.write_text(json.dumps(payload, ensure_ascii=False), encoding='utf-8')
    with socket.socket() as probe:
        probe.bind(('127.0.0.1', 0))
        port = probe.getsockname()[1]
    http = HttpMonitor(fc, port, strict_port=True, host='127.0.0.1')
    http.prepare()
    thread = threading.Thread(target=http.serve_forever, daemon=True)
    thread.start()
    try:
        test = subprocess.run(['node', str(root/'tests/pid_report_browser.cjs'),
                               f'http://127.0.0.1:{http.port}', str(report), 'gust' if 'gust' in archive else 'step'],
                              capture_output=True, text=True, timeout=60, check=False)
        assert test.returncode == 0, test.stdout+'\n'+test.stderr
    finally:
        http.stop()
        thread.join(timeout=5)
