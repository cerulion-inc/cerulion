"""Download the pinned SO-101 model files that assets.lock names.

Run from anywhere with `python3 -I tools/fetch_assets.py`; it uses only the
standard library. Each file comes from its upstream repository at the commit
the lock pins (each source's LICENSE is one of its files) and lands under
`assets/` only when its sha256 matches. A file already there with the right
digest is kept. A download that does not match is not written, any older file
at that path is deleted, and the run fails. The robot URDF is then copied to
`body/robot.urdf`, with each mesh it names at the same path relative to it
(`body/assets/`), so a URDF loader finds them. The meshes are published first
and the URDF last. Runs on the same workspace are serialized.
"""

import fcntl
import hashlib
import json
import os
import sys
import tempfile
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path, PurePosixPath

WORKSPACE = Path(__file__).resolve().parent.parent
URDF_FROM = Path("assets/so_arm100/Simulation/SO101/so101_new_calib.urdf")
URDF_TO = Path("body/robot.urdf")


class FetchError(Exception):
    """A file that cannot be fetched or does not match its pin."""


def under_assets(dest, path):
    """`assets/<dest>/<path>`, refused when the lock's path would leave assets/."""
    p = PurePosixPath(dest, path)
    if p.is_absolute() or ".." in p.parts:
        raise FetchError(f"assets.lock names a path outside assets/: {p}")
    return Path("assets", *p.parts)


def fetch(root):
    # Lock the workspace directory itself, so concurrent runs are serialized
    # without creating a lock file. The OS releases the lock if the process dies.
    fd = os.open(root, os.O_RDONLY | os.O_DIRECTORY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX)
        try:
            fetch_locked(root)
        except BaseException:
            remove_inconsistent_body(root)
            raise
    finally:
        os.close(fd)


def fetch_locked(root):
    lock = json.loads((root / "assets.lock").read_text(encoding="utf-8"))
    pinned = set()
    for source in lock["sources"]:
        for path, digest in source["files"].items():
            rel = under_assets(source["dest"], path)
            pinned.add(rel)
            refuse_symlink(root, rel)
            target = root / rel
            if target.is_file() and hashlib.sha256(target.read_bytes()).hexdigest() == digest:
                print(f"ok      {rel}")
                continue
            url = source["url"].replace("{path}", path)
            try:
                with urllib.request.urlopen(url, timeout=60) as resp:
                    data = resp.read()
            except BaseException:
                # Whatever is here failed the digest check above, so a failed
                # download must not leave it for a later reader.
                target.unlink(missing_ok=True)
                raise
            got = hashlib.sha256(data).hexdigest()
            if got != digest:
                target.unlink(missing_ok=True)
                raise FetchError(f"{url}: sha256 {got} is not the pinned {digest}; nothing was kept at {rel}")
            target.parent.mkdir(parents=True, exist_ok=True)
            refuse_symlink(root, rel)
            fd, name = tempfile.mkstemp(prefix=".fetch-", dir=target.parent)
            tmp = Path(name)
            try:
                with os.fdopen(fd, "wb") as out:
                    os.fchmod(out.fileno(), 0o644)
                    out.write(data)
                os.replace(tmp, target)
            finally:
                tmp.unlink(missing_ok=True)
            print(f"fetched {rel}")
    copies = body_copies(root, pinned)
    for dst in copies.values():
        refuse_symlink(root, dst)
    # Stage the complete set in the ignored assets/ folder before changing body/.
    with tempfile.TemporaryDirectory(prefix=".fetch-body-", dir=root / "assets") as tmp:
        staged = {}
        for i, (src, dst) in enumerate(copies.items()):
            path = Path(tmp, str(i))
            path.write_bytes((root / src).read_bytes())
            path.chmod(0o644)
            staged[dst] = path
        changed = [dst for dst, path in staged.items()
                   if not (root / dst).is_file() or (root / dst).read_bytes() != path.read_bytes()]
        meshes = [dst for dst in changed if dst != URDF_TO]
        if meshes:
            # body/robot.urdf marks a complete installation, so withdraw the old
            # one before changing any mesh beside it and publish the new one last.
            refuse_symlink(root, URDF_TO)
            (root / URDF_TO).unlink(missing_ok=True)
        order = meshes + ([URDF_TO] if meshes or URDF_TO in changed else [])
        for dst in order:
            refuse_symlink(root, dst)
            (root / dst).parent.mkdir(parents=True, exist_ok=True)
            os.replace(staged[dst], root / dst)
    print(f"copied  {URDF_TO} and {len(copies) - 1} meshes beside it")


def refuse_symlink(root, rel):
    """Refuse rel under root when it or one of its parent folders is a
    symbolic link, so nothing is read, written or deleted through a link."""
    path = root
    for part in rel.parts:
        path = path / part
        if path.is_symlink():
            raise FetchError(f"refusing to use the symbolic link at {path.relative_to(root)}")


def remove_inconsistent_body(root):
    """After a failed run, withdraw an installed URDF unless every file beside
    it matches the files assets.lock pins."""
    urdf = root / URDF_TO
    try:
        refuse_symlink(root, URDF_TO)
        if not urdf.exists():
            return
        try:
            lock = json.loads((root / "assets.lock").read_text(encoding="utf-8"))
            digests = {under_assets(source["dest"], path): digest.lower()
                       for source in lock["sources"] for path, digest in source["files"].items()}
            copies = {URDF_TO: URDF_FROM}
            for mesh in ET.parse(urdf).getroot().iter("mesh"):
                name = PurePosixPath(mesh.get("filename", ""))
                copies[Path(URDF_TO.parent, *name.parts)] = Path(URDF_FROM.parent, *name.parts)
            for dst, src in copies.items():
                refuse_symlink(root, dst)
                path = root / dst
                if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != digests.get(src):
                    break
            else:
                return
        except (OSError, ValueError, KeyError, TypeError, AttributeError, ET.ParseError, FetchError):
            # The installed set cannot be verified; a later reader must not
            # mistake a partial one for a complete installation.
            pass
        urdf.unlink(missing_ok=True)
    except (OSError, FetchError):
        # Never follow a symbolic link or mask the error that failed the fetch.
        return


def body_copies(root, pinned):
    """{fetched file: body/ path}: the URDF and each mesh it names, at the same
    path relative to the copy. Refused when the URDF names a mesh the lock does
    not pin (a pinned path never holds `..` or a root), so nothing is copied from
    an unverified file or to a place outside body/."""
    copies = {URDF_FROM: URDF_TO}
    for mesh in ET.parse(root / URDF_FROM).getroot().iter("mesh"):
        name = PurePosixPath(mesh.get("filename", ""))
        src = Path(URDF_FROM.parent, *name.parts)
        if src not in pinned:
            raise FetchError(f"{URDF_FROM} names a mesh that assets.lock does not pin: {name}")
        copies[src] = Path(URDF_TO.parent, *name.parts)
    return copies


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
