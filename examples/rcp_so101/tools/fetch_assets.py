"""Download the pinned SO-101 model files that assets.lock names.

Run from anywhere with `python3 -I tools/fetch_assets.py`; it uses only the
standard library. Each file comes from its upstream repository at the commit
the lock pins (each source's LICENSE is one of its files) and lands under
`assets/` only when its sha256 matches. A file already there with the right
digest is kept. The robot URDF is then copied to `body/robot.urdf`, with each
mesh it names at the same path relative to it (`body/assets/`), so a URDF loader
finds them.

A run locks the workspace, validates everything it can know before downloading,
downloads and verifies what is missing, parses the URDF, stages every file, and
only then publishes, with `body/robot.urdf` last. If the lock, or a URDF already
on disk that matches it, is invalid, the run changes nothing. With a valid lock
and URDF, before any download, the run removes every pinned asset that does not
match the lock, and removes `body/robot.urdf` if that file or any mesh it names
does not match it or cannot be used safely. Those are the only installed files
it removes. Refused body mesh destinations then stop the run before downloading.
Runs on the same workspace are serialized.
"""

import fcntl
import hashlib
import io
import json
import os
import re
import sys
import tempfile
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path, PurePosixPath

WORKSPACE = Path(__file__).resolve().parent.parent
URDF_FROM = Path("assets/so_arm100/Simulation/SO101/so101_new_calib.urdf")
URDF_TO = Path("body/robot.urdf")
SHA256 = re.compile(r"[0-9a-f]{64}")


class FetchError(Exception):
    """A file that cannot be fetched or does not match its pin."""


def under_assets(dest, path):
    """`assets/<dest>/<path>`, refused when the lock's path would leave assets/."""
    p = PurePosixPath(dest, path)
    if p.is_absolute() or ".." in p.parts:
        raise FetchError(f"assets.lock names a path outside assets/: {p}")
    rel = Path("assets", *p.parts)
    if rel == Path("assets"):
        raise FetchError("assets.lock names assets/ itself instead of a file")
    return rel


def check_collisions(paths):
    """Refuse two files where one would also have to be the other's folder."""
    paths = set(paths)
    for path in sorted(paths):
        for parent in path.parents:
            if parent in paths:
                raise FetchError(f"{parent} is named as a file and as a parent folder of {path}")


def check_path(root, rel):
    """Refuse a symbolic link on rel, or a file where rel needs a folder."""
    path = root
    for i, part in enumerate(rel.parts):
        path = path / part
        if path.is_symlink():
            raise FetchError(f"refusing to use the symbolic link at {path.relative_to(root)}")
        if not path.exists():
            return
        last = i == len(rel.parts) - 1
        if last and not path.is_file():
            raise FetchError(f"{path.relative_to(root)} is not a regular file")
        if not last and not path.is_dir():
            raise FetchError(f"{path.relative_to(root)} is not a directory")


def matches(path, digest):
    return path.is_file() and hashlib.sha256(path.read_bytes()).hexdigest() == digest


def read_lock(root):
    """{asset path: (url, sha256)} for the whole lock, or FetchError."""
    lock = json.loads((root / "assets.lock").read_text(encoding="utf-8"))
    if not isinstance(lock, dict) or not isinstance(lock.get("sources"), list):
        raise FetchError("assets.lock must be an object with a list of sources")
    plan = {}
    for source in lock["sources"]:
        if (not isinstance(source, dict) or not isinstance(source.get("dest"), str)
                or not isinstance(source.get("url"), str) or not isinstance(source.get("files"), dict)):
            raise FetchError("each source in assets.lock needs a url, a dest and a files object")
        for path, digest in source["files"].items():
            rel = under_assets(source["dest"], path)
            if not isinstance(digest, str) or not SHA256.fullmatch(digest):
                raise FetchError(f"assets.lock has an invalid sha256 for {rel}")
            if rel in plan:
                raise FetchError(f"assets.lock pins {rel} more than once")
            check_path(root, rel)
            plan[rel] = (source["url"].replace("{path}", path), digest)
    if URDF_FROM not in plan:
        raise FetchError(f"assets.lock does not pin {URDF_FROM}")
    check_collisions(plan)
    check_path(root, URDF_TO)
    return plan


def body_copies(urdf, plan):
    """{asset file: body/ path}: the URDF and each mesh it names."""
    copies = {URDF_FROM: URDF_TO}
    targets = {URDF_TO: URDF_FROM}
    for mesh in ET.parse(io.BytesIO(urdf)).getroot().iter("mesh"):
        name = PurePosixPath(mesh.get("filename", ""))
        src = Path(URDF_FROM.parent, *name.parts)
        if src not in plan:
            raise FetchError(f"{URDF_FROM} names a mesh that assets.lock does not pin: {name}")
        dst = Path(URDF_TO.parent, *name.parts)
        if targets.setdefault(dst, src) != src:
            raise FetchError(f"{URDF_FROM} names more than one file for {dst}")
        copies[src] = dst
    check_collisions(targets)
    return copies


def preflight_body(root, plan, keep):
    """Validate any local URDF that matches the lock. Return whether the body is
    complete and any refused body destination, whose error waits until the
    installed files that no longer match have been removed."""
    installed = matches(root / URDF_TO, plan[URDF_FROM][1])
    local = URDF_TO if installed else URDF_FROM if URDF_FROM in keep else None
    if local is None:
        return False, None
    copies = body_copies((root / local).read_bytes(), plan)
    ok = installed
    refused = None
    for src, dst in copies.items():
        try:
            check_path(root, dst)
        except FetchError as e:
            ok = False
            if refused is None:
                refused = e
            continue
        ok = matches(root / dst, plan[src][1]) and ok
    return ok, refused


def fetch(root):
    # Lock the workspace directory itself, so concurrent runs are serialized
    # without creating a lock file. The OS releases the lock if the process dies.
    fd = os.open(root, os.O_RDONLY | os.O_DIRECTORY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX)
        fetch_locked(root)
    finally:
        os.close(fd)


def fetch_locked(root):
    plan = read_lock(root)
    keep = {rel for rel, (_, digest) in plan.items() if matches(root / rel, digest)}
    body_ok, refused = preflight_body(root, plan, keep)

    # The only removals: installed files that do not match this valid lock or
    # whose body mesh destination is unsafe. read_lock checked URDF_TO itself.
    if not body_ok:
        (root / URDF_TO).unlink(missing_ok=True)
    for rel in plan:
        if rel not in keep:
            (root / rel).unlink(missing_ok=True)
    if refused is not None:
        raise refused

    assets = root / "assets"
    created_assets = not assets.exists()
    assets.mkdir(exist_ok=True)
    try:
        with tempfile.TemporaryDirectory(prefix=".fetch-", dir=assets) as tmp:
            staged = {}

            def put(dst, data):
                path = Path(tmp, str(len(staged)))
                path.write_bytes(data)
                staged[dst] = path

            # Obtain, verify and stage every missing asset.
            for rel, (url, digest) in plan.items():
                if rel in keep:
                    print(f"ok      {rel}")
                    continue
                with urllib.request.urlopen(url, timeout=60) as resp:
                    data = resp.read()
                got = hashlib.sha256(data).hexdigest()
                if got != digest:
                    raise FetchError(f"{url}: sha256 {got} is not the pinned {digest}; nothing was kept at {rel}")
                put(rel, data)
                print(f"fetched {rel}")

            def content(rel):
                return staged.get(rel, root / rel).read_bytes()

            # Parse the URDF and stage the complete body.
            copies = body_copies(content(URDF_FROM), plan)
            for src, dst in copies.items():
                check_path(root, dst)
                if not body_ok and not matches(root / dst, plan[src][1]):
                    put(dst, content(src))

            # Publish assets and meshes, then the URDF last.
            order = [dst for dst in staged if dst != URDF_TO]
            if URDF_TO in staged:
                order.append(URDF_TO)
            for dst in order:
                check_path(root, dst)
                (root / dst).parent.mkdir(parents=True, exist_ok=True)
                os.replace(staged[dst], root / dst)
    finally:
        if created_assets and assets.is_dir() and not any(assets.iterdir()):
            assets.rmdir()
    print(f"copied  {URDF_TO} and {len(copies) - 1} meshes beside it")


def main(root=WORKSPACE):
    try:
        fetch(root)
    except (FetchError, OSError, ValueError, KeyError, ET.ParseError) as e:
        print(f"fetch_assets: {e}", file=sys.stderr)
        return 1
    print("fetch_assets: every file matches assets.lock")
    return 0


if __name__ == "__main__":
    sys.exit(main())
