import re
from importlib.metadata import version
from pathlib import Path

try:
    import tomllib
except ModuleNotFoundError:  # Python 3.10
    tomllib = None  # type: ignore[assignment]

_SEMVER_PRERELEASE = re.compile(
    r"^(?P<base>\d+\.\d+\.\d+)-(?P<tag>alpha|a|beta|b|rc|dev)\.(?P<num>\d+)$"
)
_PEP440_TAGS = {"alpha": "a", "a": "a", "beta": "b", "b": "b", "rc": "rc", "dev": ".dev"}
_TOML_STRING_KV = re.compile(r'^\s*(name|version)\s*=\s*"([^"]+)"\s*(?:#.*)?$')


def _normalize_cargo_version(raw: str) -> str:
    match = _SEMVER_PRERELEASE.fullmatch(raw)
    if match is None:
        return raw
    return f"{match.group('base')}{_PEP440_TAGS[match.group('tag')]}{match.group('num')}"


def _read_cargo_package(manifest: Path) -> dict[str, str]:
    if tomllib is not None:
        with manifest.open("rb") as file:
            package = tomllib.load(file).get("package", {})
        return package if isinstance(package, dict) else {}
    in_package = False
    package: dict[str, str] = {}
    for line in manifest.read_text(encoding="utf-8").splitlines():
        stripped = line.strip()
        if not stripped or stripped.startswith("#"):
            continue
        if stripped.startswith("["):
            in_package = stripped == "[package]"
            continue
        if in_package:
            match = _TOML_STRING_KV.match(line)
            if match is not None:
                package[match.group(1)] = match.group(2)
    return package


def _resolve_version() -> str:
    parents = Path(__file__).resolve().parents
    if len(parents) >= 3:
        source, crate = parents[1], parents[2]
        manifest = crate / "Cargo.toml"
        if source.name == "python" and crate.name == "cerulion_py" and manifest.is_file():
            package = _read_cargo_package(manifest)
            if package.get("name") == "cerulion_py":
                return _normalize_cargo_version(package["version"])
    return version("cerulion")


__version__: str = _resolve_version()
