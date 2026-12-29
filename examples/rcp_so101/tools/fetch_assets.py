"""Download the pinned SO-101 model files that assets.lock names.

Run from anywhere with `python3 -I tools/fetch_assets.py`; it uses only the
standard library. Each file comes from its upstream repository at the commit
the lock pins (each source's LICENSE is one of its files) and lands under
`assets/` only when its sha256 matches. A file already there with the right
digest is kept. A download that does not match is not written, any older file
at that path is deleted, and the run fails. The robot URDF is then copied to
`body/robot.urdf`, with each mesh it names at the same path relative to it
(`body/assets/`), so a URDF loader finds them.
"""

import hashlib
import json
import shutil
import sys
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
            target.write_bytes(data)
            print(f"fetched {rel}")
    copies = body_copies(root, pinned)
    for dst in copies.values():
        refuse_symlink(root, dst)
    for src, dst in copies.items():
        (root / dst).parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(root / src, root / dst)
    print(f"copied  {URDF_TO} and {len(copies) - 1} meshes beside it")


def refuse_symlink(root, rel):
    """Refuse rel under root when it or one of its parent folders is a
    symbolic link, so nothing is read, written or deleted through a link."""
    path = root
    for part in rel.parts:
        path = path / part
        if path.is_symlink():
            raise FetchError(f"refusing to use the symbolic link at {path.relative_to(root)}")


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
