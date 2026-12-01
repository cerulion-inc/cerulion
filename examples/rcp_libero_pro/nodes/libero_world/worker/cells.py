"""Resolve a catalog cell and verify its checkouts and data before simulator import."""

from dataclasses import dataclass, field
import hashlib
import io
import json
import os
from pathlib import Path, PurePosixPath
import pickle
import re
import subprocess
import zipfile


PINS = {
    "libero_commit": "8f1084e3132a39270c3a13ebe37270a43ece2a01",
    "libero_pro_commit": "eafdb809426b13153aa1e4c42d6601844217dfec",
}
TREE_PINS = {
    "libero_commit": "99f4ada3f1d62e026fc9ff2390eb4ff8a1760e60",
    "libero_pro_commit": "afa43e29238aab2e4bca08af028602291012494f",
}
SUITES = frozenset(f"libero_{family}_{variant}"
                   for family in ("goal", "spatial", "object", "10")
                   for variant in ("swap", "task"))
CELL_ID = re.compile(r"(pro_(?:goal|spatial|object|10)_(?:swap|task)_t[0-9]{2})_i([0-9]{2})")
DIGEST_LINE = re.compile(r"([a-f0-9]{64}) [ *](.+)")
FORBIDDEN_SUFFIXES = frozenset({".py", ".pyc", ".pyo", ".pth", ".so", ".dylib", ".pyd"})
EGG_INFO_FILES = frozenset({
    "PKG-INFO", "SOURCES.txt", "dependency_links.txt", "eager_resources.txt",
    "top_level.txt", "requires.txt", "not-zip-safe", "entry_points.txt",
    "namespace_packages.txt",
})


class CellError(ValueError):
    """The cell, its checkout, or its data does not match the pins."""


@dataclass(frozen=True)
class Cell:
    id: str
    init_index: int
    bddl: Path
    init_bytes: bytes = field(repr=False)
    num_inits: int


def _select(catalog, cell_id):
    if catalog["schema"] != "cerulion.libero_pro.cells/1":
        raise CellError("unsupported cell catalog schema")
    if any(catalog["pins"].get(key) != pin for key, pin in PINS.items()):
        raise CellError("the cell catalog has unexpected LIBERO commit pins")
    cell_id = cell_id or catalog["default_cell"]
    match = CELL_ID.fullmatch(cell_id)
    if not match:
        raise CellError(f"invalid cell ID: {cell_id!r}")
    prefix, index = match[1], int(match[2])
    suites = catalog["suites"]
    if set(suites) - SUITES:
        raise CellError("the cell catalog contains an unknown LIBERO-PRO suite")
    entries = [(suite, task) for suite, record in suites.items()
               for task in record["tasks"] if task["id_prefix"] == prefix]
    if len(entries) != 1:
        raise CellError(f"unknown or ambiguous cell ID: {cell_id!r}")
    suite, task = entries[0]
    count = task["num_inits"]
    if type(count) is not int or not 0 <= index < count:
        raise CellError(f"init index is out of range for {cell_id!r}")
    return cell_id, index, suite, task


def _relative(raw):
    # Reject aliases in the catalog before resolving any path on disk.
    if raw.startswith("./"):
        raw = raw[2:]
    if "\\" in raw or any(part in ("", ".", "..") for part in raw.split("/")):
        raise CellError(f"unsafe benchmark path: {raw!r}")
    return PurePosixPath(raw)


def _digests(path):
    result = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        match = DIGEST_LINE.fullmatch(line)
        if not match:
            raise CellError("malformed benchmark SHA-256 manifest")
        key = _relative(match[2])
        if key in result:
            raise CellError(f"duplicate benchmark SHA-256 pin: {key}")
        result[key] = match[1]
    return result


def _allowed_extra_entry(rel_str, allowed_extra, allow_egg_info):
    rel = PurePosixPath(rel_str)
    if "__pycache__" in rel.parts or rel.suffix.lower() in FORBIDDEN_SUFFIXES:
        return False
    if rel_str in allowed_extra:
        return True
    if (allow_egg_info and len(rel.parts) == 2 and rel.parts[0].endswith(".egg-info")
            and rel.parts[1] in EGG_INFO_FILES):
        return True
    return False


def _verify_checkout(repo, pin, allowed_extra=frozenset(), allow_egg_info=False, tree_pin=None):
    if not repo.is_dir():
        raise CellError(f"missing {repo.name} checkout")
    git_dir = repo / ".git"
    if git_dir.is_symlink() or not git_dir.is_dir():
        raise CellError(f"{repo.name} checkout must have a local .git directory")
    if (git_dir / "info" / "grafts").exists():
        raise CellError(f"{repo.name} checkout contains git grafts")
    # Ignore ambient Git overrides and disable object replacements so this
    # check always observes the genuine pinned commit and tree on disk.
    env = {key: val for key, val in os.environ.items() if not key.startswith("GIT_")}
    env.update({
        "GIT_NO_REPLACE_OBJECTS": "1",
        "GIT_CONFIG_NOSYSTEM": "1",
        "GIT_CONFIG_GLOBAL": os.devnull,
    })

    def git(*args, text=True):
        return subprocess.run(
            ["git", "--no-replace-objects", "--no-optional-locks", "-C", str(repo),
             "-c", "core.fsmonitor=false", *args],
            env=env, capture_output=True, text=text, check=False,
        )

    replace_refs = git("for-each-ref", "refs/replace/")
    if replace_refs.returncode or replace_refs.stdout.strip():
        raise CellError(f"{repo.name} checkout contains git replace refs")
    head = git("rev-parse", "--git-dir", "--show-toplevel", "HEAD", "HEAD^{tree}")
    lines = head.stdout.splitlines()
    if (head.returncode or len(lines) != 4 or lines[:3] != [".git", str(repo.resolve()), pin]
            or (tree_pin is not None and lines[3] != tree_pin)):
        raise CellError(f"{repo.name} checkout does not match the pinned HEAD")
    # Index flags such as skip-worktree or assume-unchanged can hide tracked edits from git diff.
    ls = git("ls-files", "-v")
    if ls.returncode or any(line and not line.startswith("H ") for line in ls.stdout.splitlines()):
        raise CellError(f"{repo.name} checkout has non-default git index flags")
    if git("diff", "--quiet", "--no-ext-diff", "--no-textconv", "--ignore-submodules=none", "HEAD", "--").returncode:
        raise CellError(f"{repo.name} checkout has modified tracked files or cannot be checked")
    status = git("status", "--porcelain=v1", "--ignored", "--untracked-files=all", "-z", text=False)
    if status.returncode:
        raise CellError(f"{repo.name} checkout status check failed")
    for entry in status.stdout.split(b"\0"):
        if not entry:
            continue
        code = entry[:2].decode("ascii", errors="replace")
        rel = entry[3:].decode("utf-8", errors="replace")
        if code in ("??", "!!") and _allowed_extra_entry(rel, allowed_extra, allow_egg_info):
            continue
        raise CellError(f"{repo.name} checkout has unexpected or unverified file: {code} {rel}")


def verify_config(bx_dir, checkout, yaml_module):
    """Verify liberopro-config/config.yaml stays inside bx_dir and targets the verified checkout."""
    try:
        config_dir = (bx_dir / "liberopro-config").resolve(strict=True)
        config_file = (config_dir / "config.yaml").resolve(strict=True)
        if not config_dir.is_relative_to(bx_dir) or not config_file.is_relative_to(bx_dir) or not config_file.is_file():
            raise CellError("LIBERO-PRO configuration escapes the benchmark directory")
        parsed = yaml_module.safe_load(config_file.read_text(encoding="utf-8"))
        if not isinstance(parsed, dict):
            raise CellError("LIBERO-PRO configuration must be a mapping")
        libero_pkg = (checkout / "libero").resolve(strict=True)
        data_root = (libero_pkg / "libero").resolve(strict=True)
        expected = {
            "benchmark_root": data_root,
            "bddl_files": data_root / "bddl_files",
            "init_states": data_root / "init_files",
            "assets": data_root / "assets",
            "datasets": libero_pkg / "datasets",
        }
        for key, want in expected.items():
            raw = parsed.get(key)
            if not isinstance(raw, str) or not raw:
                raise CellError(f"LIBERO-PRO configuration missing {key}")
            got = Path(raw).resolve()
            if got != want.resolve():
                raise CellError(f"LIBERO-PRO configuration {key} does not match the pinned checkout")
        return config_dir
    except CellError:
        raise
    except (OSError, getattr(yaml_module, "YAMLError", ValueError), ValueError, TypeError) as exc:
        raise CellError(f"cannot verify LIBERO-PRO configuration: {exc}") from exc


def _verified_asset(root, suite, raw, directory, suffix, digests):
    relative = _relative(raw)
    if relative.parts[:2] != (directory, suite) or relative.suffix != suffix:
        raise CellError(f"asset does not belong to {suite}: {raw!r}")
    digest = digests.get(relative)
    if digest is None:
        raise CellError(f"asset has no SHA-256 pin: {relative}")
    path = root.joinpath(relative).resolve(strict=True)
    if not path.is_relative_to(root) or not path.is_file():
        raise CellError(f"asset is not a file inside LIBERO-PRO: {relative}")
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != digest:
        raise CellError(f"SHA-256 mismatch: {relative}")
    return path, data


def load_cell(catalog, sha256, bx_dir, cell_id=""):
    """Resolve and verify both selected data files before returning a cell."""
    try:
        cell_id, index, suite, task = _select(json.loads(catalog.read_text(encoding="utf-8")), cell_id)
        digests = _digests(sha256)
        pro_allowed = frozenset(f"libero/libero/{rel.as_posix()}" for rel in digests)
        _verify_checkout(
            bx_dir / "LIBERO", PINS["libero_commit"],
            allow_egg_info=True, tree_pin=TREE_PINS["libero_commit"],
        )
        _verify_checkout(
            bx_dir / "LIBERO-PRO", PINS["libero_pro_commit"],
            allowed_extra=pro_allowed, tree_pin=TREE_PINS["libero_pro_commit"],
        )
        checkout = (bx_dir / "LIBERO-PRO").resolve(strict=True)
        root = checkout.joinpath("libero", "libero").resolve(strict=True)
        if not root.is_relative_to(checkout):
            raise CellError("LIBERO-PRO data root escapes the checkout")
        bddl, _ = _verified_asset(root, suite, task["bddl"], "bddl_files", ".bddl", digests)
        _, init_bytes = _verified_asset(root, suite, task["init"], "init_files", ".pruned_init", digests)
        return Cell(cell_id, index, bddl, init_bytes, task["num_inits"])
    except CellError:
        raise
    except (OSError, KeyError, TypeError, AttributeError, RuntimeError, ValueError, json.JSONDecodeError) as exc:
        raise CellError(f"cannot load pinned benchmark cell: {exc}") from exc


class _InitUnpickler(pickle.Unpickler):
    ALLOWED = frozenset({
        ("numpy.core.multiarray", "_reconstruct"),
        ("numpy", "ndarray"),
        ("numpy", "dtype"),
        ("_codecs", "encode"),
    })

    def find_class(self, module, name):
        if (module, name) not in self.ALLOWED:
            raise pickle.UnpicklingError(f"disallowed init global: {module}.{name}")
        return super().find_class(module, name)

    def persistent_load(self, pid):
        raise pickle.UnpicklingError("persistent init references are not allowed")


def load_init_states(cell):
    """Unpickle the verified archive bytes without calling torch.load."""
    try:
        with zipfile.ZipFile(io.BytesIO(cell.init_bytes)) as archive:
            names = [name for name in archive.namelist() if name.endswith("/data.pkl")]
            if len(names) != 1:
                raise CellError("init archive must have exactly one data.pkl")
            return _InitUnpickler(io.BytesIO(archive.read(names[0]))).load()
    except CellError:
        raise
    except (zipfile.BadZipFile, pickle.UnpicklingError, EOFError, ValueError, KeyError, AttributeError) as exc:
        raise CellError(f"cannot decode pinned init archive: {exc}") from exc
