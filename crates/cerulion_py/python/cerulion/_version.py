import re
import tomllib
from importlib.metadata import version
from pathlib import Path

_SEMVER_PRERELEASE = re.compile(
    r"^(?P<base>\d+\.\d+\.\d+)-(?P<tag>alpha|a|beta|b|rc|dev)\.(?P<num>\d+)$"
)
_PEP440_TAGS = {"alpha": "a", "a": "a", "beta": "b", "b": "b", "rc": "rc", "dev": ".dev"}


def _normalize_cargo_version(raw: str) -> str:
    match = _SEMVER_PRERELEASE.fullmatch(raw)
    if match is None:
        return raw
    return f"{match.group('base')}{_PEP440_TAGS[match.group('tag')]}{match.group('num')}"


def _resolve_version() -> str:
    parents = Path(__file__).resolve().parents
    if len(parents) >= 3:
        source, crate = parents[1], parents[2]
        manifest = crate / "Cargo.toml"
        if source.name == "python" and crate.name == "cerulion_py" and manifest.is_file():
            with manifest.open("rb") as file:
                package = tomllib.load(file).get("package", {})
            if package.get("name") == "cerulion_py":
                return _normalize_cargo_version(package["version"])
    return version("cerulion")


__version__: str = _resolve_version()
