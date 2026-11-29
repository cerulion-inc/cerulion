"""Download the pinned SO-101 model files that assets.lock names.

Run from anywhere with `python3 -I tools/fetch_assets.py`; it uses only the
standard library. Each file comes from its upstream repository at the commit
the lock pins, is checked against its sha256, and lands under `assets/`; the
robot URDF is then copied to `body/robot.urdf`. A download whose digest
differs is deleted and the run fails, and a file already there stays until a
download matches. Files already present with the right digest are kept.
`--check` verifies the files on disk and downloads nothing.

Each source's upstream LICENSE is fetched beside its files.
"""

import argparse
import hashlib
import json
import os
import shutil
import sys
import tempfile
import urllib.request
from pathlib import Path, PurePosixPath

WORKSPACE = Path(__file__).resolve().parent.parent
LOCK = WORKSPACE / "assets.lock"
TIMEOUT_S = 60
CHUNK = 1 << 20


class FetchError(Exception):
    """A file that cannot be fetched or does not match its pin."""


def sha256_of(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(CHUNK), b""):
            h.update(block)
    return h.hexdigest()


def safe_relative(text):
    """A lock path as a relative path that stays inside the workspace."""
    p = PurePosixPath(text)
    if p.is_absolute() or not p.parts or any(part in ("", ".", "..") for part in p.parts):
        raise FetchError(f"assets.lock names an unsafe path: {text!r}")
    return Path(*p.parts)


def load_lock(path):
    with open(path, encoding="utf-8") as f:
        lock = json.load(f)
    if lock.get("schema") != 1:
        raise FetchError(f"{path.name}: unknown schema {lock.get('schema')!r}, this tool reads schema 1")
    return lock


def plan(lock):
    """Every file as `(url, target path, sha256)`, and every copy as `(source, target)`."""
    files = []
    for source in lock["sources"]:
        if not source["url"].startswith("https://"):
            raise FetchError(f"source {source['name']}: only https URLs are fetched")
        dest = safe_relative(source["dest"])
        names = {f["path"] for f in source["files"]}
        if source["license_file"] not in names:
            raise FetchError(f"source {source['name']}: its license file is not in its file list")
        for entry in source["files"]:
            rel = safe_relative(entry["path"])
            digest = entry["sha256"].lower()
            if len(digest) != 64 or any(c not in "0123456789abcdef" for c in digest):
                raise FetchError(f"{entry['path']}: the pinned sha256 is not 64 hex digits")
            url = source["url"].replace("{path}", rel.as_posix())
            files.append((url, WORKSPACE / dest / rel, digest))
    copies = [(WORKSPACE / safe_relative(c["from"]), WORKSPACE / safe_relative(c["to"])) for c in lock["copies"]]
    return files, copies


def download(url, target, digest):
    """Fetch `url` into `target` only when its bytes hash to `digest`."""
    target.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=target.parent, prefix=".fetch-")
    try:
        h = hashlib.sha256()
        with os.fdopen(fd, "wb") as out, urllib.request.urlopen(url, timeout=TIMEOUT_S) as resp:
            for block in iter(lambda: resp.read(CHUNK), b""):
                h.update(block)
                out.write(block)
        got = h.hexdigest()
        if got != digest:
            raise FetchError(f"{url}: sha256 {got} does not match the pinned {digest}; the download was deleted")
        os.replace(tmp, target)
    finally:
        if os.path.exists(tmp):
            os.unlink(tmp)


def fetch(files, copies, check_only):
    bad = []
    for url, target, digest in files:
        rel = target.relative_to(WORKSPACE)
        if target.is_file() and sha256_of(target) == digest:
            print(f"ok      {rel}")
            continue
        if check_only:
            bad.append(f"{rel}: missing or not the pinned file")
            continue
        # A file already there is replaced only once the download matches.
        download(url, target, digest)
        print(f"fetched {rel}")
    for src, dst in copies:
        rel = dst.relative_to(WORKSPACE)
        if not src.is_file():
            bad.append(f"{rel}: its source {src.relative_to(WORKSPACE)} is missing")
            continue
        if dst.is_file() and sha256_of(dst) == sha256_of(src):
            print(f"ok      {rel}")
            continue
        if check_only:
            bad.append(f"{rel}: missing or not a copy of {src.relative_to(WORKSPACE)}")
            continue
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(src, dst)
        print(f"copied  {rel}")
    if bad:
        raise FetchError("; ".join(bad))


def main(argv):
    ap = argparse.ArgumentParser(description="Download the pinned SO-101 model files that assets.lock names.")
    ap.add_argument("--check", action="store_true", help="verify the files on disk, download nothing")
    args = ap.parse_args(argv)
    try:
        files, copies = plan(load_lock(LOCK))
        fetch(files, copies, args.check)
    except (FetchError, OSError, ValueError, KeyError) as e:
        print(f"fetch_assets: {e}", file=sys.stderr)
        return 1
    print(f"fetch_assets: {len(files)} files and {len(copies)} copy match assets.lock")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
