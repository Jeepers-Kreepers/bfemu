"""Неизменённый пример реальной записи Blackbox, отдельно от эмулируемого флеша."""
from __future__ import annotations

from functools import lru_cache
import hashlib
from pathlib import Path
import site
import sysconfig

NAME = 'Blackbox Log Example Oscar 4S 5inch Freestyle.BBL'
DOWNLOAD_NAME = 'REAL_FLIGHT_BETAFLIGHT_431.BBL'
SHA256 = 'df7de197044ebaa79544d9ef3edaa4c64b59c9678cdea25d08c26169119a3886'
SIZE = 5755136


def candidates():
    """Исходный репозиторий либо каталог данных установленного пакета."""
    paths = [Path(__file__).resolve().parent.parent / 'sample_bbl' / NAME]
    data = sysconfig.get_path('data')
    if data:
        paths.append(Path(data) / 'share' / 'bfemu' / 'sample_bbl' / NAME)
    userbase = site.getuserbase()
    if userbase:
        paths.append(Path(userbase) / 'share' / 'bfemu' / 'sample_bbl' / NAME)
    return paths


@lru_cache(maxsize=4)
def _read_verified(path: Path, size: int, mtime_ns: int) -> bytes | None:
    """Не выдавать случайно подменённый файл за исследованный образец."""
    try:
        data = path.read_bytes()
    except OSError:
        return None
    if len(data) != size or size != SIZE or hashlib.sha256(data).hexdigest() != SHA256:
        return None
    return data


def example_bytes() -> bytes | None:
    for path in candidates():
        try:
            stat = path.stat()
        except OSError:
            continue
        if stat.st_size == SIZE:
            data = _read_verified(path, stat.st_size, stat.st_mtime_ns)
            if data is not None:
                return data
    return None
