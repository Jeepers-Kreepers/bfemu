from __future__ import annotations

def test_windows_emulator_launchers_open_browser_after_http_is_ready(repo_root):
    expected = {
        "run_windows.bat": "http://127.0.0.1:8088/",
        "run_windows_com.bat": "http://127.0.0.1:8088/",
        "run_windows_debug.bat": "http://127.0.0.1:8088/",
        "run_sitl_wsl.bat": "http://127.0.0.1:18788/aircraft#sitl-experiment",
    }
    for filename, url in expected.items():
        content = (repo_root / filename).read_bytes()
        assert b"\r\n" in content and b"\n" not in content.replace(b"\r\n", b"")
        text = content.decode("ascii")
        assert "open_browser_when_ready.ps1" in text
        assert url in text
        assert text.index("open_browser_when_ready.ps1") < text.index("wsl.exe --cd" if filename == "run_sitl_wsl.bat" else "%PY% -u -m bfemu")


def test_browser_waiter_polls_then_opens_bounded_url(repo_root):
    script = (repo_root / "tools" / "open_browser_when_ready.ps1").read_text(encoding="ascii")
    assert "Invoke-WebRequest" in script
    assert "Start-Process $Url" in script
    assert "TimeoutSeconds = 90" in script
    assert "Start-Sleep -Seconds 1" in script
