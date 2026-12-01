"""Fetch the pinned Panda model and, optionally, the LIBERO-PRO benchmark.

Run with python3 -I tools/fetch_assets.py from the example, or pass the path
to this script from another directory. Use --with-benchmark to fetch the
benchmark, --bench-from DIR to materialize verified local checkouts and data,
or --install-venv to also set up the simulator environment with uv.
"""

import argparse
from contextlib import contextmanager
import hashlib
import json
import os
import re
import secrets
import stat
import subprocess
import sys
import tempfile
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path, PurePosixPath
from urllib.parse import quote

WORKSPACE = Path(__file__).resolve().parent.parent
URDF_TO = Path("body/robot.urdf")
PACKAGE_URI = "package://example-robot-data/robots/panda_description/"
DATA_ROOT = Path("libero/libero")
BENCH_REPOS = (("LIBERO", "libero"), ("LIBERO-PRO", "libero_pro"))
BENCH_TREES = {
    "libero": "99f4ada3f1d62e026fc9ff2390eb4ff8a1760e60",
    "libero_pro": "afa43e29238aab2e4bca08af028602291012494f",
}
SHA256_RE = re.compile(r"[0-9a-fA-F]{64}")
EGG_INFO_FILES = frozenset({
    "PKG-INFO", "SOURCES.txt", "dependency_links.txt", "eager_resources.txt",
    "top_level.txt", "requires.txt", "not-zip-safe", "entry_points.txt",
    "namespace_packages.txt",
})
MACROS_PRIVATE = """import robosuite.macros as _macros

__all__ = []
_macros.FILE_LOGGING_LEVEL = None
"""

_O_CLOEXEC = getattr(os, "O_CLOEXEC", 0)
_O_NOFOLLOW = getattr(os, "O_NOFOLLOW", 0)
_O_DIRECTORY = getattr(os, "O_DIRECTORY", 0)
_O_DIR = os.O_RDONLY | _O_DIRECTORY | _O_NOFOLLOW | _O_CLOEXEC
_O_READ = os.O_RDONLY | _O_NOFOLLOW | _O_CLOEXEC
_O_CREATE = os.O_WRONLY | os.O_CREAT | os.O_EXCL | _O_NOFOLLOW | _O_CLOEXEC


class FetchError(Exception):
    """An input is unsafe, unpinned, or fails verification."""


def load_json_unique(path):
    """Parse JSON while refusing duplicate keys in any object."""
    def no_duplicates(pairs):
        out = {}
        for key, value in pairs:
            if key in out:
                raise FetchError(f"duplicate JSON key in {path.name}: {key!r}")
            out[key] = value
        return out

    return json.loads(path.read_text(encoding="utf-8"), object_pairs_hook=no_duplicates)


def relative(value):
    if not isinstance(value, str):
        raise FetchError(f"expected a relative path string, got {type(value).__name__}")
    if "\\" in value:
        raise FetchError(f"expected a relative path without parent traversal: {value!r}")
    parts = value.split("/")
    if not parts or any(part in ("", ".", "..") or Path(part).name != part for part in parts):
        raise FetchError(f"expected a relative path without parent traversal: {value!r}")
    return Path(*parts)


def mesh_relative(value):
    """Normalize harmless `.` components in URDF mesh paths while refusing escapes."""
    if not isinstance(value, str) or not value or "\\" in value or value.startswith("/"):
        raise FetchError(f"expected a relative path without parent traversal: {value!r}")
    raw_parts = value.split("/")
    if any(part in ("", "..") for part in raw_parts):
        raise FetchError(f"expected a relative path without parent traversal: {value!r}")
    parts = tuple(part for part in raw_parts if part != ".")
    if not parts or any(Path(part).name != part for part in parts):
        raise FetchError(f"expected a relative path without parent traversal: {value!r}")
    return Path(*parts)


def under_assets(*parts):
    return Path("assets").joinpath(*(relative(part) for part in parts))


def parse_digest(digest, label):
    if not isinstance(digest, str) or not SHA256_RE.fullmatch(digest):
        raise FetchError(f"invalid SHA-256 digest for {label}")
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
                raise FetchError(f"refusing symbolic link or non-directory in managed path: {part}") from exc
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
            elif not stat.S_ISREG(st.st_mode) and not stat.S_ISDIR(st.st_mode):
                raise FetchError(f"unexpected file type in managed path: {rel}")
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


def sha256_regular_at(root_fd, rel):
    """Return lowercase sha256 of a regular file under root_fd, or None if absent."""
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
            digest = hashlib.sha256()
            with os.fdopen(fd, "rb") as handle:
                for chunk in iter(lambda: handle.read(1024 * 1024), b""):
                    digest.update(chunk)
            return digest.hexdigest()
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


def atomic_write_stream_at(root_fd, rel, src, expected=None):
    """Write stream to rel under root_fd using dir_fd + O_NOFOLLOW + atomic replace."""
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
            digest = hashlib.sha256()
            with os.fdopen(fd, "wb") as dst:
                while True:
                    chunk = src.read(1024 * 1024)
                    if not chunk:
                        break
                    digest.update(chunk)
                    dst.write(chunk)
            if expected is not None:
                actual = digest.hexdigest()
                if actual != expected:
                    raise FetchError(f"{name}: sha256 {actual} does not match {expected}")
            os.replace(tmp_name, name, src_dir_fd=parent_fd, dst_dir_fd=parent_fd)
        except BaseException:
            try:
                os.unlink(tmp_name, dir_fd=parent_fd)
            except FileNotFoundError:
                pass
            raise


def atomic_write_bytes_at(root_fd, rel, data):
    import io
    atomic_write_stream_at(root_fd, rel, io.BytesIO(data))


def fetch_file_at(root_fd, rel, url, expected):
    existing = sha256_regular_at(root_fd, rel)
    if existing == expected:
        return
    if existing is not None:
        unlink_regular_at(root_fd, rel)
    with urllib.request.urlopen(url, timeout=60) as response:
        atomic_write_stream_at(root_fd, rel, response, expected)


def body_copies(root_fd, urdf, pinned):
    """Return {dst_rel: src_rel} for the URDF and each pinned mesh it references."""
    urdf_bytes = read_regular_at(root_fd, urdf)
    if urdf_bytes is None or hashlib.sha256(urdf_bytes).hexdigest() != pinned[urdf][1]:
        raise FetchError(f"missing or modified fetched URDF: {urdf}")
    copies = {URDF_TO: urdf}
    for mesh in ET.fromstring(urdf_bytes).iter("mesh"):
        filename = mesh.get("filename", "")
        if not filename.startswith(PACKAGE_URI):
            raise FetchError(f"{urdf} names a mesh outside the Panda package: {filename!r}")
        path = mesh_relative(filename[len(PACKAGE_URI):])
        if path.parts[0] != "meshes" or len(path.parts) < 2:
            raise FetchError(f"{urdf} names a mesh outside the meshes directory: {filename!r}")
        src = urdf.parent.parent / path
        if src not in pinned:
            raise FetchError(f"{urdf} names a mesh that assets.lock does not pin: {filename!r}")
        dst = URDF_TO.parent / path
        if dst == URDF_TO:
            raise FetchError(f"{urdf} names a mesh colliding with {URDF_TO}")
        if dst in copies and copies[dst] != src:
            raise FetchError(f"{urdf} maps two meshes to the same destination: {dst}")
        copies[dst] = src
    return copies


def parse_lock(root):
    lock = load_json_unique(root / "assets.lock")
    if not isinstance(lock, dict) or "urdf" not in lock or "sources" not in lock:
        raise FetchError("assets.lock must be a JSON object with urdf and sources")
    urdf = under_assets(lock["urdf"])
    sources = lock["sources"]
    if not isinstance(sources, list):
        raise FetchError("assets.lock sources must be a list")
    pinned = {}
    for source in sources:
        if not isinstance(source, dict):
            raise FetchError("assets.lock source entry must be an object")
        dest = source.get("dest")
        url_template = source.get("url")
        files = source.get("files")
        if not isinstance(url_template, str) or not isinstance(files, dict):
            raise FetchError("assets.lock source requires string url and object files")
        under_assets(dest)
        for path, raw_digest in files.items():
            rel = under_assets(dest, path)
            if rel in pinned:
                raise FetchError(f"invalid or duplicate asset pin: {rel}")
            digest = parse_digest(raw_digest, rel)
            pinned[rel] = (url_template.replace("{path}", quote(path)), digest)
    if urdf not in pinned:
        raise FetchError(f"assets.lock does not pin its URDF: {urdf}")
    return urdf, pinned


def fetch_robot(root):
    urdf, pinned = parse_lock(root)
    with open_root(root) as root_fd:
        for rel in pinned:
            check_no_symlinks(root_fd, rel)
        check_no_symlinks(root_fd, URDF_TO)
        for rel, (url, digest) in pinned.items():
            fetch_file_at(root_fd, rel, url, digest)
        copies = body_copies(root_fd, urdf, pinned)
        for dst in copies:
            check_no_symlinks(root_fd, dst)
        for dst, src in copies.items():
            data = read_regular_at(root_fd, src)
            if data is None:
                raise FetchError(f"missing verified asset: {src}")
            expected = pinned[src][1]
            if hashlib.sha256(data).hexdigest() != expected:
                raise FetchError(f"{src}: digest changed before copying to {dst}")
            atomic_write_bytes_at(root_fd, dst, data)
    print(f"Panda model verified: {URDF_TO} and {len(copies) - 1} meshes")


def benchmark_manifest(root):
    scene = root / "scene"
    cells = load_json_unique(scene / "cells.json")
    entries = [task[field] for suite in cells["suites"].values()
               for task in suite["tasks"] for field in ("bddl", "init")]
    data = {}
    for line in (scene / "LIBERO-PRO-data.sha256").read_text(encoding="utf-8").splitlines():
        digest, name = line.split(maxsplit=1)
        path = relative(name[2:] if name.startswith("./") else name)
        if path in data:
            raise FetchError(f"invalid or duplicate benchmark pin: {name}")
        data[path] = parse_digest(digest, name)
    if len(entries) != 160 or len(data) != 160 or {relative(name) for name in entries} != data.keys():
        raise FetchError("cells.json must name all 160 pinned benchmark files exactly once")
    return cells["pins"], data


def git(tree, *args, check=True, **kwargs):
    env = {k: v for k, v in os.environ.items() if not k.startswith("GIT_")}
    env.update({
        "GIT_NO_REPLACE_OBJECTS": "1",
        "GIT_CONFIG_NOSYSTEM": "1",
        "GIT_CONFIG_GLOBAL": os.devnull,
    })
    return subprocess.run(
        ["git", "--no-replace-objects", "--no-optional-locks", "-C", str(tree),
         "-c", "core.fsmonitor=false", *args],
        check=check, env=env, **kwargs,
    )


def verify_checkout(tree, commit, allowed_extra=frozenset(), allow_egg_info=False, tree_pin=None):
    """Verify HEAD, tree, tracked files without replace/index bypasses, and no unexpected extras."""
    git_dir = tree / ".git"
    if git_dir.is_symlink() or not git_dir.is_dir() or not (tree / DATA_ROOT).is_dir():
        raise FetchError(f"{tree.name} is not a benchmark checkout")
    if (git_dir / "info" / "grafts").exists():
        raise FetchError(f"{tree.name} contains git grafts")
    replace_refs = git(tree, "for-each-ref", "refs/replace/", capture_output=True, text=True)
    if replace_refs.stdout.strip():
        raise FetchError(f"{tree.name} contains git replace refs")
    top = git(tree, "rev-parse", "--git-dir", "--show-toplevel", "HEAD", "HEAD^{tree}",
              capture_output=True, text=True)
    lines = top.stdout.splitlines()
    if (len(lines) != 4 or lines[:3] != [".git", str(tree.resolve()), commit]
            or (tree_pin is not None and lines[3] != tree_pin)):
        raise FetchError(f"{tree.name} does not match pinned commit {commit}")
    # Reject skip-worktree / assume-unchanged index flags that hide tracked edits from git diff.
    ls = git(tree, "ls-files", "-v", capture_output=True, text=True)
    for line in ls.stdout.splitlines():
        if line and not line.startswith("H "):
            raise FetchError(f"{tree.name} has non-default git index flags: {line}")
    if git(tree, "diff", "--quiet", "--no-ext-diff", "--no-textconv", "--ignore-submodules=none",
           "HEAD", "--", check=False).returncode != 0:
        raise FetchError(f"{tree.name} has changes to its tracked files")
    status = git(tree, "status", "--porcelain=v1", "--ignored", "--untracked-files=all", "-z",
                 capture_output=True)
    allowed = {(DATA_ROOT / rel).as_posix() for rel in allowed_extra}
    for entry in status.stdout.split(b"\0"):
        if not entry:
            continue
        code = entry[:2].decode("ascii", errors="replace")
        rel = entry[3:].decode("utf-8", errors="replace")
        if code in ("??", "!!"):
            if rel in allowed:
                continue
            parts = PurePosixPath(rel).parts
            if allow_egg_info and len(parts) == 2 and parts[0].endswith(".egg-info") and parts[1] in EGG_INFO_FILES:
                continue
        raise FetchError(f"{tree.name} has unexpected file in checkout: {code} {rel}")


def verify_data(tree, pins):
    with open_root(tree) as tree_fd:
        for rel, digest in pins.items():
            target = DATA_ROOT / rel
            actual = sha256_regular_at(tree_fd, target)
            if actual != digest:
                raise FetchError(f"benchmark file missing or does not match SHA-256: {rel}")


def materialize_commit(stage, source_url, commit, *, local=False):
    stage.mkdir()
    git(stage, "init", "--quiet")
    fetch_args = ["fetch", "--quiet", "--depth", "1"]
    if local:
        fetch_args += ["--upload-pack", "git -c uploadpack.allowReachableSHA1InWant=true upload-pack"]
    git(stage, *fetch_args, source_url, commit)
    git(stage, "checkout", "--quiet", "--detach", "FETCH_HEAD")


def copy_verified_data(src_tree, dst_tree, pins):
    """Copy only the hash-verified data files from src_tree to dst_tree without symlinks."""
    with open_root(src_tree) as src_fd, open_root(dst_tree) as dst_fd:
        for rel, digest in pins.items():
            target = DATA_ROOT / rel
            data = read_regular_at(src_fd, target)
            if data is None or hashlib.sha256(data).hexdigest() != digest:
                raise FetchError(f"benchmark file missing or does not match SHA-256: {rel}")
            atomic_write_bytes_at(dst_fd, target, data)


def populate_checkout(tree, repo, commit, source, data, data_url, *, allow_egg_info=False, tree_pin=None):
    allowed = frozenset(data)
    if tree.exists():
        verify_checkout(tree, commit, allowed_extra=allowed, allow_egg_info=allow_egg_info, tree_pin=tree_pin)
        if data:
            verify_data(tree, data)
        return
    with tempfile.TemporaryDirectory(dir=tree.parent, prefix=f".{tree.name}-") as temp:
        stage = Path(temp) / tree.name
        if source is None:
            materialize_commit(stage, repo, commit)
            with open_root(stage) as stage_fd:
                for rel, digest in data.items():
                    fetch_file_at(stage_fd, DATA_ROOT / rel,
                                  f"{data_url}/{quote(rel.as_posix())}", digest)
        else:
            # Fetch only the immutable commit object from the local git store; never copy
            # untracked files, symlinks, or working-tree overrides from source.
            materialize_commit(stage, source.resolve().as_uri(), commit, local=True)
            if data:
                copy_verified_data(source, stage, data)
        verify_checkout(stage, commit, allowed_extra=allowed, allow_egg_info=allow_egg_info, tree_pin=tree_pin)
        if data:
            verify_data(stage, data)
        stage.rename(tree)


def write_configs(bx):
    with open_root(bx) as bx_fd:
        for name, config_dir in (("LIBERO", "libero-config"), ("LIBERO-PRO", "liberopro-config")):
            libero = bx / name / "libero"
            configs = {
                "benchmark_root": libero / "libero",
                "bddl_files": libero / "libero/bddl_files",
                "init_states": libero / "libero/init_files",
                "datasets": libero / "datasets",
                "assets": libero / "libero/assets",
            }
            content = "".join(f"{key}: {json.dumps(str(value))}\n" for key, value in configs.items())
            atomic_write_bytes_at(bx_fd, Path(config_dir, "config.yaml"), content.encode("utf-8"))


def fetch_benchmark(root, bench_from):
    pins, data = benchmark_manifest(root)
    with open_root(root) as root_fd:
        check_no_symlinks(root_fd, Path("assets/bx"))
        with open_dir_chain(root_fd, ("assets", "bx"), create=True):
            pass
        for name, _ in BENCH_REPOS:
            check_no_symlinks(root_fd, Path("assets/bx") / name)
    bx = root / "assets" / "bx"
    if bench_from is not None:
        bench_from = bench_from.resolve()
        for name, key in BENCH_REPOS:
            src = bench_from / name
            if not (src / ".git").exists():
                raise FetchError(f"{src} is not a git repository")
            rev = git(src, "rev-parse", "--verify", f"{pins[f'{key}_commit']}^{{commit}}",
                      capture_output=True, text=True, check=False)
            if rev.returncode != 0 or rev.stdout.strip() != pins[f"{key}_commit"]:
                raise FetchError(f"{src} does not contain pinned commit {pins[f'{key}_commit']}")
        verify_data(bench_from / "LIBERO-PRO", data)

    url = f"https://huggingface.co/datasets/{pins['data_dataset']}/resolve/{pins['data_revision']}"
    for name, key in BENCH_REPOS:
        populate_checkout(
            bx / name, pins[f"{key}_repo"], pins[f"{key}_commit"],
            None if bench_from is None else bench_from / name,
            data if name == "LIBERO-PRO" else {}, url,
            allow_egg_info=(name == "LIBERO"),
            tree_pin=BENCH_TREES[key],
        )
    write_configs(bx)
    print(f"Benchmark verified: both commits and {len(data)} data files")
    return bx


def install_venv(root, bx):
    with open_root(root) as root_fd:
        check_no_symlinks(root_fd, Path("sim"))
        check_no_symlinks(root_fd, Path("sim/.venv"))
    project = root / "sim"
    venv = root / "sim/.venv"
    env = dict(os.environ, UV_PROJECT_ENVIRONMENT=str(venv))
    subprocess.run(["uv", "sync", "--locked", "--project", str(project)], check=True, env=env)
    python = venv / "bin/python"
    subprocess.run(
        ["uv", "pip", "install", "--python", str(python), "--no-deps", "-e", str(bx / "LIBERO"),
         "--config-settings", "editable_mode=compat"], check=True,
    )
    purelib = Path(subprocess.check_output(
        [str(python), "-I", "-c", 'import sysconfig; print(sysconfig.get_path("purelib"))'], text=True,
    ).strip())
    with open_root(venv) as venv_fd:
        rel = purelib.relative_to(venv) / "robosuite/macros_private.py"
        atomic_write_bytes_at(venv_fd, rel, MACROS_PRIVATE.encode("utf-8"))
    print("Simulator environment configured in sim/.venv")


def main(root=WORKSPACE, argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n", 1)[0])
    parser.add_argument("--with-benchmark", action="store_true", help="also fetch LIBERO and LIBERO-PRO")
    parser.add_argument("--bench-from", type=Path, metavar="DIR", help="copy verified local benchmark trees")
    parser.add_argument("--install-venv", action="store_true", help="also sync sim/.venv and install LIBERO")
    args = parser.parse_args(argv)
    root = root.resolve()
    try:
        fetch_robot(root)
        if args.with_benchmark or args.bench_from is not None or args.install_venv:
            bx = fetch_benchmark(root, args.bench_from)
            if args.install_venv:
                install_venv(root, bx)
    except (FetchError, OSError, ValueError, KeyError, TypeError, AttributeError,
            ET.ParseError, subprocess.CalledProcessError) as exc:
        print(f"fetch_assets: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
