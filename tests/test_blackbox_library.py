from __future__ import annotations

import hashlib
import pytest

from bfemu import blackbox_library as library
from bfemu.blackbox_library_page import page


def test_manifest_has_two_pinned_sources_and_skips_empty_files():
    assert {entry["repository"] for entry in library.ENTRIES} == {
        "pichim/bf_controller_tuning",
        "aprskalo1/betaflight-blackbox-analyzer",
    }
    assert all(entry["blob"] and entry["revision"] for entry in library.ENTRIES)
    assert any(entry["size"] == 0 for entry in library.ENTRIES)


def test_selected_verified_examples_are_tracked_and_download_without_network(tmp_path, monkeypatch):
    selected = [entry for entry in library.ENTRIES if entry.get("bundled")]
    assert len(selected) == 2
    for entry in selected:
        bundled = library.bundled_path(entry)
        assert bundled is not None and bundled.is_file()
        assert library.verified(tmp_path, entry)
        assert library.download(tmp_path, entry["id"]) == bundled


def test_git_blob_hash_and_atomic_local_download(tmp_path, monkeypatch):
    data = b"H Product:Blackbox flight data recorder\n"
    entry = {
        "id": "example", "repository": "test/repo", "revision": "abc",
        "path": "logs/example.BBL", "size": len(data),
        "blob": hashlib.sha1(f"blob {len(data)}\0".encode() + data).hexdigest(),
    }
    monkeypatch.setitem(library.BY_ID, entry["id"], entry)

    class Response:
        def __init__(self):
            self.data = data

        def __enter__(self):
            return self

        def __exit__(self, *_):
            pass

        def read(self, size=-1):
            if size < 0:
                size = len(self.data)
            result, self.data = self.data[:size], self.data[size:]
            return result

    monkeypatch.setattr(library.urllib.request, "urlopen", lambda *_args, **_kwargs: Response())
    target = library.download(tmp_path, entry["id"])
    assert target.read_bytes() == data
    assert library.verified(tmp_path, entry)
    assert library.download(tmp_path, entry["id"]) == target
    target.write_bytes(b"tampered")
    assert not library.verified(tmp_path, entry)


def test_download_rejects_truncated_response(tmp_path, monkeypatch):
    entry = {"id": "truncated", "repository": "test/repo", "revision": "abc",
             "path": "x.BFL", "size": 10, "blob": "bad"}
    monkeypatch.setitem(library.BY_ID, entry["id"], entry)

    class Response:
        def __enter__(self):
            return self

        def __exit__(self, *_):
            pass

        def __init__(self):
            self.sent = False

        def read(self, _size=-1):
            if self.sent:
                return b""
            self.sent = True
            return b"short"

    monkeypatch.setattr(library.urllib.request, "urlopen", lambda *_args, **_kwargs: Response())
    with pytest.raises(ValueError, match="неполный"):
        library.download(tmp_path, entry["id"])
    assert not list(tmp_path.glob("*.BFL"))


def test_catalog_page_documents_study_scope(tmp_path):
    html = page(tmp_path, "NAV", "STYLE", "test-build")
    assert "pichim/bf_controller_tuning" in html
    assert "aprskalo1/betaflight-blackbox-analyzer" in html
    assert "не пересчитывает её" in html
    assert "включён в Git · SHA-1 Git проверена" in html
    assert all(entry["id"] in html for entry in library.ENTRIES if entry["size"])

