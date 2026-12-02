"""Каталог исходных BBL/BFL: закреплённые Git blobs, загрузка без изменения флеша."""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import tempfile
import threading
import urllib.request

MANIFEST = Path(__file__).parent / "data" / "blackbox_library.json"
ENTRIES = json.loads(MANIFEST.read_text(encoding="utf-8"))
BY_ID = {entry["id"]: entry for entry in ENTRIES}
_lock = threading.Lock()


def directory(fc) -> Path:
    # При --eeprom none библиотека всё равно сохраняется между запусками.
    root = fc.eeprom_path.parent if fc.eeprom_path else Path.home() / ".bfemu"
    return root / "blackbox_library"


def file_path(root: Path, entry: dict) -> Path:
    return root / (entry["id"] + Path(entry["path"]).suffix.upper())


def blob_digest(path: Path, size: int) -> str:
    digest = hashlib.sha1(f"blob {size}\0".encode())  # формат Git object
    with path.open("rb") as stream:
        while chunk := stream.read(1024 * 1024):
            digest.update(chunk)
    return digest.hexdigest()


def bundled_path(entry: dict) -> Path | None:
    relative = entry.get("bundled")
    if not relative:
        return None
    # Manifest paths are repository-relative, never user-supplied HTTP paths.
    return Path(__file__).resolve().parent.parent / relative


def verified(root: Path, entry: dict) -> bool:
    for path in (bundled_path(entry), file_path(root, entry)):
        if path is None:
            continue
        try:
            if path.stat().st_size == entry["size"] and blob_digest(path, entry["size"]) == entry["blob"]:
                return True
        except OSError:
            continue
    return False


def download(root: Path, key: str) -> Path:
    entry = BY_ID.get(key)
    if not entry or not entry["size"]:
        raise ValueError("Неизвестный или пустой файл")
    included = bundled_path(entry)
    if included is not None:
        if not verified(root, entry):
            raise ValueError("Встроенный файл отсутствует или не прошёл проверку Git blob")
        return included
    if not _lock.acquire(blocking=False):
        raise RuntimeError("Другая загрузка уже выполняется")
    try:
        if verified(root, entry):
            return file_path(root, entry)
        root.mkdir(parents=True, exist_ok=True)
        request = urllib.request.Request(
            f"https://api.github.com/repos/{entry['repository']}/git/blobs/{entry['blob']}",
            headers={"Accept": "application/vnd.github.raw+json", "User-Agent": "bfemu-blackbox-library"},
        )
        temp = None
        try:
            with tempfile.NamedTemporaryFile(dir=root, prefix=".download-", delete=False) as stream:
                temp = Path(stream.name)
                with urllib.request.urlopen(request, timeout=45) as response:
                    remaining = entry["size"]
                    while remaining:
                        chunk = response.read(min(1024 * 1024, remaining))
                        if not chunk:
                            raise ValueError("Источник вернул неполный файл")
                        stream.write(chunk)
                        remaining -= len(chunk)
                    if response.read(1):
                        raise ValueError("Размер файла не совпадает с каталогом")
            if blob_digest(temp, entry["size"]) != entry["blob"]:
                raise ValueError("Контрольная сумма файла не совпадает с GitHub")
            os.replace(temp, file_path(root, entry))
            return file_path(root, entry)
        finally:
            if temp is not None:
                temp.unlink(missing_ok=True)
    finally:
        _lock.release()
