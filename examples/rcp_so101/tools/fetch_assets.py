"""Download the pinned SO-101 model files that assets.lock names.

Run from anywhere with `python3 -I tools/fetch_assets.py`; it uses only the
standard library. Each file comes from its upstream repository at the commit
the lock pins (each source's LICENSE is one of its files) and lands under
`assets/` only when its sha256 matches. A file already there with the right
digest is kept. A download that does not match is not written, any older file
at that path is deleted, and the run fails. The robot URDF is then copied to
`body/robot.urdf`.
"""

import hashlib
import json
import shutil
import sys
import urllib.request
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
    for source in lock["sources"]:
        for path, digest in source["files"].items():
            rel = under_assets(source["dest"], path)
            target = root / rel
            if target.is_file() and hashlib.sha256(target.read_bytes()).hexdigest() == digest:
                print(f"ok      {rel}")
                continue
            url = source["url"].replace("{path}", path)
            with urllib.request.urlopen(url, timeout=60) as resp:
                data = resp.read()
            got = hashlib.sha256(data).hexdigest()
            if got != digest:
                target.unlink(missing_ok=True)
                raise FetchError(f"{url}: sha256 {got} is not the pinned {digest}; nothing was kept at {rel}")
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(data)
            print(f"fetched {rel}")
    (root / URDF_TO).parent.mkdir(exist_ok=True)
    shutil.copyfile(root / URDF_FROM, root / URDF_TO)
    print(f"copied  {URDF_TO}")


def main(root=WORKSPACE):
    try:
        fetch(root)
    except (FetchError, OSError, ValueError, KeyError) as e:
        print(f"fetch_assets: {e}", file=sys.stderr)
        return 1
    print("fetch_assets: every file matches assets.lock")
    return 0


if __name__ == "__main__":
    sys.exit(main())
