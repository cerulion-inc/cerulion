"""Download the pinned SO-101 model files that assets.lock names.

Run from anywhere with `python3 -I tools/fetch_assets.py`; it uses only the
standard library. Each file comes from its upstream repository at the commit
the lock pins (each source's LICENSE is one of its files) and lands under
`assets/` only when its sha256 matches. A file already there with the right
digest is kept. A download that does not match is not written, any older file
at that path is deleted, and the run fails. The lock's `urdf` file is copied to
`body/robot.urdf`, with each mesh it names at the same path relative to it
(`body/assets/`), so a URDF loader finds them.
"""

from contextlib import contextmanager
import hashlib
import io
import json
import os
import re
import secrets
import stat
import sys
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path, PurePosixPath

WORKSPACE = Path(__file__).resolve().parent.parent
URDF_TO = Path("body/robot.urdf")
SHA256_RE = re.compile(r"[0-9a-fA-F]{64}")

_O_CLOEXEC = getattr(os, "O_CLOEXEC", 0)
_O_NOFOLLOW = getattr(os, "O_NOFOLLOW", 0)
_O_DIRECTORY = getattr(os, "O_DIRECTORY", 0)
_O_DIR = os.O_RDONLY | _O_DIRECTORY | _O_NOFOLLOW | _O_CLOEXEC
_O_READ = os.O_RDONLY | _O_NOFOLLOW | _O_CLOEXEC
_O_CREATE = os.O_WRONLY | os.O_CREAT | os.O_EXCL | _O_NOFOLLOW | _O_CLOEXEC


class FetchError(Exception):
    """A file that cannot be fetched or does not match its pin."""


def load_json_unique(root_fd, name):
    """Parse a regular JSON file at root_fd while refusing duplicate object keys."""
    raw = read_regular_at(root_fd, Path(name))
    if raw is None:
        raise FetchError(f"missing {name}")

    def no_duplicates(pairs):
        out = {}
        for key, value in pairs:
            if key in out:
                raise FetchError(f"duplicate JSON key in {name}: {key!r}")
            out[key] = value
        return out

    return json.loads(raw.decode("utf-8"), object_pairs_hook=no_duplicates)


def under_assets(*paths):
    """Join relative lock paths under assets/ without normalizing components."""
    if any(not isinstance(path, str) for path in paths):
        raise FetchError("assets.lock paths must be strings")
    parts = [part for path in paths for part in path.split("/")]
    if any(part in ("", ".", "..") or "\\" in part or Path(part).name != part for part in parts):
        raise FetchError(f"assets.lock names an invalid path under assets/: {'/'.join(paths)}")
    return Path("assets", *parts)


def parse_digest(digest, rel):
    if not isinstance(digest, str) or not SHA256_RE.fullmatch(digest):
        raise FetchError(f"assets.lock has an invalid sha256 for {rel}")
    return digest.lower()


@contextmanager
def open_root(root):
    fd = os.open(root, os.O_RDONLY | _O_DIRECTORY | _O_CLOEXEC)
    try:
        yield fd
    finally:
        os.close(fd)


@contextmanager
def open_dir_chain(root_fd, parts, *, create=False):
    cur = os.dup(root_fd)
    try:
        for part in parts:
            if create:
                try:
                    os.mkdir(part, 0o777, dir_fd=cur)
                except FileExistsError:
                    pass
            try:
                nxt = os.open(part, _O_DIR, dir_fd=cur)
            except OSError as exc:
                raise FetchError(f"refusing symbolic link or non-directory in path: {part}") from exc
            os.close(cur)
            cur = nxt
        yield cur
    finally:
        os.close(cur)


def check_no_symlinks(root_fd, rel):
    """Refuse any existing symbolic link along rel before mutating or fetching."""
    parts = rel.parts
    cur = os.dup(root_fd)
    try:
        for i, part in enumerate(parts):
            try:
                st = os.lstat(part, dir_fd=cur)
            except FileNotFoundError:
                return
            if stat.S_ISLNK(st.st_mode):
                raise FetchError(f"refusing symbolic link in managed path: {rel}")
            if i + 1 < len(parts):
                if not stat.S_ISDIR(st.st_mode):
                    raise FetchError(f"expected directory in managed path: {rel}")
                nxt = os.open(part, _O_DIR, dir_fd=cur)
                os.close(cur)
                cur = nxt
            elif not stat.S_ISREG(st.st_mode):
                raise FetchError(f"expected a regular file in managed path: {rel}")
    finally:
        os.close(cur)


def read_regular_at(root_fd, rel):
    """Read a regular file under root_fd without following symlinks, or None if absent."""
    parts = rel.parts
    try:
        with open_dir_chain(root_fd, parts[:-1], create=False) as parent_fd:
            try:
                fd = os.open(parts[-1], _O_READ, dir_fd=parent_fd)
            except FileNotFoundError:
                return None
            except OSError as exc:
                raise FetchError(f"refusing symbolic link in managed path: {rel}") from exc
            try:
                if not stat.S_ISREG(os.fstat(fd).st_mode):
                    raise FetchError(f"expected a regular file: {rel}")
            except BaseException:
                os.close(fd)
                raise
            with os.fdopen(fd, "rb") as handle:
                return handle.read()
    except FetchError as exc:
        if isinstance(exc.__cause__, FileNotFoundError):
            return None
        raise


def unlink_regular_at(root_fd, rel):
    parts = rel.parts
    try:
        with open_dir_chain(root_fd, parts[:-1], create=False) as parent_fd:
            try:
                st = os.lstat(parts[-1], dir_fd=parent_fd)
            except FileNotFoundError:
                return
            if stat.S_ISLNK(st.st_mode) or not stat.S_ISREG(st.st_mode):
                raise FetchError(f"refusing symbolic link or non-regular file in managed path: {rel}")
            os.unlink(parts[-1], dir_fd=parent_fd)
    except FetchError as exc:
        if isinstance(exc.__cause__, FileNotFoundError):
            return
        raise


def atomic_write_bytes_at(root_fd, rel, data):
    """Write bytes to rel under root_fd using dir_fd + O_NOFOLLOW + atomic replace."""
    parts = rel.parts
    name = parts[-1]
    with open_dir_chain(root_fd, parts[:-1], create=True) as parent_fd:
        try:
            st = os.lstat(name, dir_fd=parent_fd)
        except FileNotFoundError:
            st = None
        if st is not None and (stat.S_ISLNK(st.st_mode) or not stat.S_ISREG(st.st_mode)):
            raise FetchError(f"refusing symbolic link or non-regular file in managed path: {rel}")
        tmp_name = f".{name}.tmp.{os.getpid()}.{secrets.token_hex(8)}"
        fd = os.open(tmp_name, _O_CREATE, 0o644, dir_fd=parent_fd)
        try:
            with os.fdopen(fd, "wb") as dst:
                dst.write(data)
            os.replace(tmp_name, name, src_dir_fd=parent_fd, dst_dir_fd=parent_fd)
        except BaseException:
            try:
                os.unlink(tmp_name, dir_fd=parent_fd)
            except FileNotFoundError:
                pass
            raise


def parse_lock(root_fd):
    lock = load_json_unique(root_fd, "assets.lock")
    if not isinstance(lock, dict) or "urdf" not in lock or "sources" not in lock:
        raise FetchError("assets.lock requires a urdf path and sources list")
    urdf = under_assets(lock["urdf"])
    sources = lock["sources"]
    if not isinstance(sources, list):
        raise FetchError("assets.lock sources must be a list")
    downloads = []
    pinned = {}
    for source in sources:
        if not isinstance(source, dict):
            raise FetchError("assets.lock source must be an object")
        dest = source.get("dest")
        url_template = source.get("url")
        files = source.get("files")
        if not isinstance(url_template, str) or not isinstance(files, dict):
            raise FetchError("assets.lock source requires string url and object files")
        under_assets(dest)
        for path, raw_digest in files.items():
            rel = under_assets(dest, path)
            if rel in pinned:
                raise FetchError(f"assets.lock pins {rel} more than once")
            digest = parse_digest(raw_digest, rel)
            pinned[rel] = digest
            downloads.append((rel, url_template.replace("{path}", path), digest))
    if urdf not in pinned:
        raise FetchError(f"assets.lock does not pin its urdf: {urdf}")
    return urdf, downloads, pinned


def fetch(root):
    with open_root(root) as root_fd:
        urdf, downloads, pinned = parse_lock(root_fd)
        for rel, _, _ in downloads:
            check_no_symlinks(root_fd, rel)
        check_no_symlinks(root_fd, URDF_TO)
        for rel, url, digest in downloads:
            existing = read_regular_at(root_fd, rel)
            if existing is not None and hashlib.sha256(existing).hexdigest() == digest:
                print(f"ok      {rel}")
                continue
            with urllib.request.urlopen(url, timeout=60) as resp:
                data = resp.read()
            got = hashlib.sha256(data).hexdigest()
            if got != digest:
                unlink_regular_at(root_fd, rel)
                raise FetchError(
                    f"{url}: sha256 {got} is not the pinned {digest}; nothing was kept at {rel}"
                )
            atomic_write_bytes_at(root_fd, rel, data)
            print(f"fetched {rel}")
        copies = body_copies(root_fd, urdf, pinned)
        for dst in copies:
            check_no_symlinks(root_fd, dst)
        for dst, src in copies.items():
            data = read_regular_at(root_fd, src)
            if data is None or hashlib.sha256(data).hexdigest() != pinned[src]:
                raise FetchError(f"{src}: digest changed before copying to {dst}")
            atomic_write_bytes_at(root_fd, dst, data)
        print(f"copied  {URDF_TO} and {len(copies) - 1} meshes beside it")


def body_copies(root_fd, urdf, pinned):
    """{body/ path: fetched file}: the URDF and each mesh it names, at the same
    path relative to the copy. Refused when the URDF names a mesh the lock does
    not pin or a path that escapes or overwrites body/robot.urdf."""
    urdf_bytes = read_regular_at(root_fd, urdf)
    if urdf_bytes is None or hashlib.sha256(urdf_bytes).hexdigest() != pinned[urdf]:
        raise FetchError(f"missing or modified fetched urdf: {urdf}")
    copies = {URDF_TO: urdf}
    for mesh in ET.parse(io.BytesIO(urdf_bytes)).getroot().iter("mesh"):
        raw = mesh.get("filename", "")
        if not raw or "\\" in raw or raw.startswith("/"):
            raise FetchError(f"{urdf} names a mesh that leaves its folder: {raw!r}")
        raw_parts = raw.split("/")
        if any(p in ("", "..") for p in raw_parts):
            raise FetchError(f"{urdf} names a mesh that leaves its folder: {raw!r}")
        parts = tuple(p for p in raw_parts if p != ".")
        if not parts:
            raise FetchError(f"{urdf} names a mesh that leaves its folder: {raw!r}")
        name = PurePosixPath(*parts)
        src = Path(urdf.parent, *name.parts)
        if src not in pinned:
            raise FetchError(f"{urdf} names a mesh that assets.lock does not pin: {name}")
        dst = Path(URDF_TO.parent, *name.parts)
        if dst == URDF_TO:
            raise FetchError(f"{urdf} names a mesh colliding with {URDF_TO}: {name}")
        if dst in copies and copies[dst] != src:
            raise FetchError(f"{urdf} maps two meshes to {dst}")
        copies[dst] = src
    return copies


def main(root=WORKSPACE):
    try:
        fetch(root)
    except (FetchError, OSError, ValueError, KeyError, TypeError, AttributeError, ET.ParseError) as e:
        print(f"fetch_assets: {e}", file=sys.stderr)
        return 1
    print("fetch_assets: every file matches assets.lock")
    return 0


if __name__ == "__main__":
    sys.exit(main())
