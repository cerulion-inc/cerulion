#!/usr/bin/env python3
"""Derive the portable Cerulion wheel and verify the release files."""

from __future__ import annotations

import argparse
import base64
import csv
import hashlib
import io
import re
import stat
import subprocess
import sys
import tempfile
import tomllib
import zipfile
from dataclasses import dataclass
from email.message import EmailMessage
from email.parser import BytesParser
from email.policy import default
from pathlib import Path, PurePosixPath

from packaging.requirements import InvalidRequirement, Requirement
from packaging.utils import canonicalize_name, parse_wheel_filename
from packaging.version import InvalidVersion, Version

EXPECTED_NATIVE_TAGS = frozenset({
    "cp310-cp310-manylinux_2_28_x86_64",
    "cp310-cp310-manylinux_2_28_aarch64",
    "cp310-cp310-macosx_11_0_arm64",
    "cp311-abi3-manylinux_2_28_x86_64",
    "cp311-abi3-manylinux_2_28_aarch64",
    "cp311-abi3-macosx_11_0_arm64",
})
PURE_TAG = "py3-none-any"
PORTABLE_FILES = (
    "cerulion/__init__.py",
    "cerulion/rcp.py",
    "cerulion/so101.py",
    "cerulion/_version.py",
    "cerulion/py.typed",
)
BASE_LICENSE_FILES = {
    "LICENSE": "LICENSE",
    "NOTICE": "docs/legal/NOTICE",
    "LICENSE-APACHE": "docs/legal/LICENSE-APACHE",
    "LICENSE-BSD-3-CLAUSE": "docs/legal/LICENSE-BSD-3-CLAUSE",
}
THIRD_PARTY_LICENSE_NAME = "THIRD-PARTY-LICENSES.md"

_BINARY_SUFFIXES = {".so", ".pyd", ".dylib", ".dll"}
_NATIVE_EXTENSION = re.compile(r"cerulion/_native(?:\.[^/]+)?\.so")
_MARKER_PLATFORMS = {
    "manylinux_2_28_x86_64": ("linux", "Linux", "x86_64", "posix"),
    "manylinux_2_28_aarch64": ("linux", "Linux", "aarch64", "posix"),
    "macosx_11_0_arm64": ("darwin", "Darwin", "arm64", "posix"),
    "macosx_10_15_x86_64": ("darwin", "Darwin", "x86_64", "posix"),
    "win_amd64": ("win32", "Windows", "AMD64", "nt"),
    "win_arm64": ("win32", "Windows", "ARM64", "nt"),
}
_FIXED_PURE_PROBES = (
    ("win_amd64", "310", "cp", "cp310"),
    ("win_amd64", "311", "cp", "cp311"),
    ("win_amd64", "314", "cp", "cp314"),
    ("macosx_10_15_x86_64", "310", "cp", "cp310"),
    ("macosx_10_15_x86_64", "313", "cp", "cp313"),
    ("macosx_10_15_x86_64", "314", "cp", "cp314"),
    ("manylinux_2_17_x86_64", "310", "cp", "cp310"),
    ("manylinux_2_17_x86_64", "311", "cp", "cp311"),
    ("musllinux_1_2_x86_64", "311", "cp", "cp311"),
    ("manylinux_2_28_x86_64", "311", "pp", "pypy311_pp73"),
    ("manylinux_2_28_x86_64", "313", "cp", "cp313t"),
    ("manylinux_2_28_x86_64", "314", "cp", "cp314t"),
)


def _safe_path(name: str) -> bool:
    parts = name.split("/")
    return all(part and part not in {".", ".."} for part in parts) and not any(
        char in name for char in ("\\", ":", "\0")
    )


def _binary_or_sbom(name: str) -> bool:
    return PurePosixPath(name).suffix.lower() in _BINARY_SUFFIXES or "sboms" in name.split("/")


def _parse_headers(data: bytes) -> EmailMessage:
    return BytesParser(policy=default).parsebytes(data)


@dataclass
class Wheel:
    path: Path
    version: Version
    tag: str
    info: str
    files: dict[str, bytes]

    def info_file(self, name: str) -> bytes:
        return self.files[f"{self.info}/{name}"]

    def license_files(self, metadata: EmailMessage) -> tuple[dict[str, bytes], list[str]]:
        licenses = {}
        errors = []
        for header in metadata.get_all("License-File", []):
            name = str(header)
            if not _safe_path(name):
                errors.append(f"unsafe License-File: {name!r}")
            elif _binary_or_sbom(name) or name.lower().endswith(".pyi"):
                errors.append(f"invalid license file type: {name}")
            elif name in licenses:
                errors.append(f"duplicate License-File: {name}")
            else:
                try:
                    licenses[name] = self.info_file(f"licenses/{name}")
                except KeyError:
                    errors.append(f"missing License-File: {name}")
        prefix = f"{self.info}/licenses/"
        for path in sorted(self.files):
            if path.startswith(prefix):
                rel = path[len(prefix):]
                if rel not in licenses:
                    errors.append(f"undeclared license file: {rel}")
        return licenses, errors


def _read_wheel(path: Path) -> Wheel:
    name, version, build, tags = parse_wheel_filename(path.name)
    if name != "cerulion":
        raise ValueError(f"expected distribution cerulion, got {name}")
    if build or len(tags) != 1 or len(path.name[:-4].split("-")) != 5:
        raise ValueError("expected one wheel tag and no build number")
    info = f"{path.name.rsplit('-', 3)[0]}.dist-info"
    files = {}
    seen = set()
    with zipfile.ZipFile(path) as archive:
        for member in archive.infolist():
            name = member.orig_filename
            if member.is_dir():
                name = name.removesuffix("/")
            if not _safe_path(name):
                raise ValueError(f"unsafe wheel path: {name!r}")
            if stat.S_ISLNK(member.external_attr >> 16):
                raise ValueError(f"wheel path is a symlink: {name}")
            if name in seen:
                raise ValueError(f"duplicate wheel path: {name}")
            seen.add(name)
            if not member.is_dir():
                files[name] = archive.read(member)
    infos = {name.split("/", 1)[0] for name in seen if name.split("/", 1)[0].endswith(".dist-info")}
    if infos != {info}:
        raise ValueError(f"expected one {info} directory, got {sorted(infos)}")
    return Wheel(path, version, str(next(iter(tags))), info, files)


def _wheel_header_errors(wheel: Wheel) -> list[str]:
    if f"{wheel.info}/WHEEL" not in wheel.files:
        return ["missing WHEEL"]
    headers = _parse_headers(wheel.info_file("WHEEL"))
    expected = {
        "Wheel-Version": "1.0",
        "Root-Is-Purelib": "true" if wheel.tag == PURE_TAG else "false",
        "Tag": wheel.tag,
    }
    return [
        f"WHEEL {key} must be {value!r}"
        for key, value in expected.items()
        if headers.get_all(key) != [value]
    ]


def _record_errors(wheel: Wheel) -> list[str]:
    path = f"{wheel.info}/RECORD"
    try:
        rows = list(csv.reader(io.StringIO(wheel.files[path].decode("utf-8"), newline=""), strict=True))
    except (KeyError, UnicodeError, csv.Error):
        return ["missing or invalid RECORD"]

    errors = []
    seen = set()
    for row in rows:
        if len(row) != 3:
            errors.append(f"invalid RECORD row: {row!r}")
            continue
        name, digest, size = row
        if name in seen:
            errors.append(f"duplicate RECORD entry: {name}")
        seen.add(name)
        if name not in wheel.files:
            errors.append(f"RECORD lists a missing file: {name}")
        elif name == path:
            if digest or size:
                errors.append("RECORD must leave its own hash and size empty")
        else:
            data = wheel.files[name]
            sha256 = base64.urlsafe_b64encode(hashlib.sha256(data).digest()).decode().rstrip("=")
            if digest != f"sha256={sha256}" or size != str(len(data)):
                errors.append(f"RECORD hash or size mismatch: {name}")

    for name in sorted(wheel.files.keys() - seen):
        errors.append(f"RECORD does not list: {name}")
    return errors


def derive_pure(native_wheel: Path, out_dir: Path) -> Path:
    wheel = _read_wheel(native_wheel)
    if wheel.tag not in EXPECTED_NATIVE_TAGS:
        raise ValueError(f"expected a native Cerulion wheel, got {wheel.tag}")
    errors = _wheel_header_errors(wheel) + _record_errors(wheel) + _member_errors(wheel, {})
    if f"{wheel.info}/METADATA" not in wheel.files:
        raise ValueError("missing METADATA")
    metadata = wheel.info_file("METADATA")
    licenses, license_errors = wheel.license_files(_parse_headers(metadata))
    errors.extend(license_errors)
    for name in PORTABLE_FILES:
        if name not in wheel.files:
            errors.append(f"missing portable file: {name}")
    if errors:
        raise ValueError("; ".join(errors))

    staged = {name: wheel.files[name] for name in PORTABLE_FILES}
    staged.update({f"{wheel.info}/licenses/{name}": data for name, data in licenses.items()})
    staged[f"{wheel.info}/METADATA"] = metadata
    staged[f"{wheel.info}/WHEEL"] = (
        b"Wheel-Version: 1.0\nGenerator: cerulion-rcp-wheel\n"
        b"Root-Is-Purelib: true\nTag: py3-none-any\n"
    )

    out_dir.mkdir(parents=True, exist_ok=True)
    expected_name = f"cerulion-{wheel.version}-{PURE_TAG}.whl"
    with tempfile.TemporaryDirectory(dir=out_dir) as tmp:
        stage = Path(tmp) / "stage"
        packed = Path(tmp) / "packed"
        packed.mkdir()
        for name, data in staged.items():
            path = stage / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)
        subprocess.run(
            [sys.executable, "-m", "wheel", "pack", str(stage), "--dest-dir", str(packed)],
            check=True,
            capture_output=True,
            text=True,
        )
        if {path.name for path in packed.iterdir()} != {expected_name}:
            raise ValueError(f"wheel pack did not produce exactly {expected_name}")
        result = out_dir / expected_name
        (packed / expected_name).replace(result)
    return result


def _marker_errors(metadata: EmailMessage, native_platform: str | None) -> list[str]:
    try:
        requirements = [Requirement(value) for value in metadata.get_all("Requires-Dist", [])]
    except InvalidRequirement as exc:
        return [f"invalid Requires-Dist: {exc}"]
    numpy = [requirement for requirement in requirements if canonicalize_name(requirement.name) == "numpy"]
    if (
        len(requirements) != 1 or len(numpy) != 1 or numpy[0].marker is None or numpy[0].url
        or numpy[0].extras or str(numpy[0].specifier) != ">=1.26"
    ):
        return ["METADATA must declare only one conditional numpy>=1.26 requirement"]

    cases = [(platform, "cpython", False) for platform in (
        "win_amd64", "win_arm64", "macosx_10_15_x86_64",
    )]
    cases.append(("manylinux_2_28_x86_64", "pypy", False))
    if native_platform is not None:
        if native_platform not in _MARKER_PLATFORMS:
            return [f"no NumPy marker environment for platform {native_platform}"]
        cases.append((native_platform, "cpython", True))

    errors = []
    for platform, implementation, expected in cases:
        os_id, system, machine, os_name = _MARKER_PLATFORMS[platform]
        for version in ("3.10", "3.11", "3.12", "3.13", "3.14"):
            environment = {
                "implementation_name": implementation,
                "implementation_version": version + ".0" if implementation == "cpython" else "7.3.19",
                "os_name": os_name,
                "platform_machine": machine,
                "platform_python_implementation": "CPython" if implementation == "cpython" else "PyPy",
                "platform_release": "",
                "platform_system": system,
                "platform_version": "",
                "python_full_version": version + ".0",
                "python_version": version,
                "sys_platform": os_id,
            }
            actual = numpy[0].marker.evaluate(environment)
            if actual != expected:
                errors.append(f"NumPy marker must be {expected} for {implementation} {version} on {platform}")
    return errors


def _metadata_errors(metadata: EmailMessage, version: Version) -> list[str]:
    errors = []
    if metadata.get_all("Name") != ["cerulion"]:
        errors.append("METADATA Name must be cerulion")
    if metadata.get_all("Version") != [str(version)]:
        errors.append(f"METADATA Version must match filename version {version}")
    if metadata.get_all("Requires-Python") != [">=3.10"]:
        errors.append("METADATA Requires-Python must be >=3.10")
    if metadata.get_all("Description-Content-Type") != ["text/markdown"] or not str(
        metadata.get_payload() or ""
    ).strip() or metadata.is_multipart():
        errors.append("METADATA must have a non-empty Markdown description")
    urls = {
        label.strip() for value in metadata.get_all("Project-URL", [])
        for label, _, url in [value.partition(",")] if url.strip()
    }
    missing_urls = {"Homepage", "Documentation", "Repository", "Issues"} - urls
    if missing_urls:
        errors.append(f"METADATA missing Project-URL labels: {', '.join(sorted(missing_urls))}")
    if metadata.get_all("License-Expression") != ["AGPL-3.0-only"]:
        errors.append("METADATA License-Expression must be AGPL-3.0-only")
    if any(value.startswith("License ::") for value in metadata.get_all("Classifier", [])):
        errors.append("METADATA must not have legacy License :: classifiers")
    return errors


def _member_errors(wheel: Wheel, licenses: dict[str, bytes]) -> list[str]:
    if wheel.tag != PURE_TAG:
        count = sum(_NATIVE_EXTENSION.fullmatch(name) is not None for name in wheel.files)
        return [] if count == 1 else [f"expected one cerulion/_native extension, got {count}"]

    errors = []
    expected = set(PORTABLE_FILES) | {f"{wheel.info}/{name}" for name in ("METADATA", "WHEEL", "RECORD")}
    expected.update(f"{wheel.info}/licenses/{name}" for name in licenses)
    for name in sorted(wheel.files.keys() - expected):
        errors.append(f"unexpected pure wheel member: {name}")
    for name in sorted(set(PORTABLE_FILES) - wheel.files.keys()):
        errors.append(f"missing portable file: {name}")
    for name in sorted(wheel.files):
        if _binary_or_sbom(name):
            errors.append(f"pure wheel contains a binary or SBOM: {name}")
    return errors


def _pip_probe_errors(dist_dir: Path, wheels: dict[str, Wheel]) -> list[str]:
    probes: list[tuple[str, str, str, str, str | None]] = [(*probe, PURE_TAG) for probe in _FIXED_PURE_PROBES]
    probes.extend([
        ("win_amd64", "39", "cp", "cp39", None),
        ("manylinux_2_28_x86_64", "39", "cp", "cp39", None),
    ])
    for tag in sorted(wheels.keys() & EXPECTED_NATIVE_TAGS):
        py_tag, abi_tag, platform = tag.split("-", 2)
        if py_tag == "cp310" and abi_tag == "cp310":
            probes.append((platform, "310", "cp", "cp310", tag))
        else:
            for version in ("311", "312", "313", "314"):
                probes.append((platform, version, "cp", f"cp{version}", tag))
            if platform != "manylinux_2_28_x86_64":
                probes.append((platform, "313", "cp", "cp313t", PURE_TAG))
    errors = []
    with tempfile.TemporaryDirectory() as tmp:
        for index, (platform, version, implementation, abi, expected_tag) in enumerate(probes):
            destination = Path(tmp) / str(index)
            result = subprocess.run(
                [
                    sys.executable, "-m", "pip", "--isolated", "download",
                    "--disable-pip-version-check", "--no-index", "--find-links", str(dist_dir.resolve()),
                    "--no-deps", "--only-binary=:all:", "--dest", str(destination),
                    "--platform", platform, "--python-version", version,
                    "--implementation", implementation, "--abi", abi, "cerulion",
                ],
                capture_output=True, text=True, check=False,
            )
            selected = sorted(path.name for path in destination.iterdir()) if destination.is_dir() else []
            if expected_tag is None:
                if result.returncode == 0 or selected:
                    errors.append(
                        f"pip selection for {platform}/{implementation}{version}/{abi}: "
                        f"expected rejection, got {selected} (exit {result.returncode})"
                    )
                continue
            expected = wheels[expected_tag].path.name
            if result.returncode or selected != [expected]:
                errors.append(
                    f"pip selection for {platform}/{implementation}{version}/{abi}: "
                    f"expected {expected}, got {selected} (exit {result.returncode})"
                    + (f": {result.stderr.strip()}" if result.stderr.strip() else "")
                )
    return errors


def verify(
    dist_dir: Path,
    *,
    crate_dir: Path,
    root_dir: Path,
    expect_version: str | None = None,
    require_third_party_inventory: bool = False,
    skip_pip_probes: bool = False,
    allow_partial_native: bool = False,
) -> list[str]:
    try:
        entries = sorted(dist_dir.iterdir())
    except OSError as exc:
        return [f"cannot list release directory: {exc}"]

    errors = []
    cargo_parsed = None
    try:
        with (crate_dir / "Cargo.toml").open("rb") as file:
            cargo_version = tomllib.load(file)["package"]["version"]
        cargo_parsed = Version(cargo_version)
    except (OSError, ValueError, KeyError, InvalidVersion) as exc:
        errors.append(f"cannot read Cargo package version: {exc}")
        cargo_version = None
    expect_parsed = None
    if expect_version is not None:
        try:
            expect_parsed = Version(expect_version)
        except InvalidVersion as exc:
            errors.append(f"invalid release tag version {expect_version}: {exc}")
        else:
            if cargo_parsed is not None and expect_parsed != cargo_parsed:
                errors.append(f"release tag version {expect_version} does not match Cargo version {cargo_version}")

    base_licenses = {}
    for name, origin in BASE_LICENSE_FILES.items():
        try:
            base_licenses[name] = (root_dir / origin).read_bytes()
        except OSError as exc:
            errors.append(f"cannot read repository license {origin}: {exc}")

    wheels = {}
    metadata_ref = None
    license_ref = None
    native_ref = None
    for path in entries:
        if path.suffix != ".whl" or not path.is_file() or path.is_symlink():
            errors.append(f"unexpected release file: {path.name}")
            continue
        try:
            wheel = _read_wheel(path)
        except (OSError, RuntimeError, ValueError, zipfile.BadZipFile) as exc:
            errors.append(f"{path.name}: {exc}")
            continue
        issues = _wheel_header_errors(wheel) + _record_errors(wheel)
        if wheel.tag in wheels:
            issues.append(f"duplicate wheel tag: {wheel.tag}")
        wheels[wheel.tag] = wheel
        if cargo_parsed is not None and wheel.version != cargo_parsed:
            issues.append(f"wheel version {wheel.version} does not match Cargo version {cargo_version}")
        if expect_parsed is not None and wheel.version != expect_parsed:
            issues.append(f"wheel version {wheel.version} does not match release tag version {expect_version}")

        licenses = {}
        raw = wheel.files.get(f"{wheel.info}/METADATA")
        if raw is None:
            issues.append("missing METADATA")
        else:
            if metadata_ref is None:
                metadata_ref = raw
            elif raw != metadata_ref:
                issues.append("METADATA differs across wheels")
            metadata = _parse_headers(raw)
            issues.extend(_metadata_errors(metadata, wheel.version))
            platform = None if wheel.tag == PURE_TAG else wheel.tag.split("-", 2)[2]
            issues.extend(_marker_errors(metadata, platform))
            licenses, license_errors = wheel.license_files(metadata)
            issues.extend(license_errors)
            if license_ref is None:
                license_ref = licenses
            elif licenses != license_ref:
                issues.append("license files differ across wheels")

        for name, data in base_licenses.items():
            if licenses.get(name) != data:
                issues.append(f"license {name} is missing or differs from the repository copy")
        if require_third_party_inventory and not licenses.get(THIRD_PARTY_LICENSE_NAME, b"").strip():
            issues.append(f"missing or empty {THIRD_PARTY_LICENSE_NAME}")

        issues.extend(_member_errors(wheel, licenses))
        if wheel.tag != PURE_TAG:
            contents = {
                name: hashlib.sha256(data).digest() for name, data in wheel.files.items()
                if name.startswith("cerulion/") and PurePosixPath(name).suffix.lower() not in _BINARY_SUFFIXES
            }
            if native_ref is None:
                native_ref = contents
            elif contents != native_ref:
                issues.append("non-binary cerulion/ files differ across native wheels")

        errors.extend(f"{path.name}: {issue}" for issue in issues)

    tags = set(wheels)
    if allow_partial_native:
        valid_set = PURE_TAG in tags and bool(tags & EXPECTED_NATIVE_TAGS) and tags <= EXPECTED_NATIVE_TAGS | {PURE_TAG}
    else:
        valid_set = tags == EXPECTED_NATIVE_TAGS | {PURE_TAG}
    if not valid_set:
        errors.append(f"unexpected wheel tag set: {', '.join(sorted(tags)) or '(empty)'}")
    if PURE_TAG in wheels and native_ref is not None:
        pure = wheels[PURE_TAG]
        for name in PORTABLE_FILES:
            if name in pure.files and hashlib.sha256(pure.files[name]).digest() != native_ref.get(name):
                errors.append(f"{pure.path.name}: portable file differs from native wheel: {name}")
    if not skip_pip_probes and valid_set:
        errors.extend(_pip_probe_errors(dist_dir, wheels))
    return errors


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    derive = commands.add_parser("derive-pure", help="copy the RCP client into a portable wheel")
    derive.add_argument("native_wheel", type=Path)
    derive.add_argument("--out-dir", type=Path, required=True)
    check = commands.add_parser("verify", help="check release wheel contents and pip selection")
    check.add_argument("dist_dir", type=Path)
    check.add_argument("--crate-dir", type=Path, required=True)
    check.add_argument("--root-dir", type=Path, required=True)
    check.add_argument("--expect-version")
    check.add_argument("--require-third-party-inventory", action="store_true")
    check.add_argument("--skip-pip-probes", action="store_true")
    check.add_argument("--allow-partial-native", action="store_true")
    args = vars(parser.parse_args())
    if args.pop("command") == "derive-pure":
        try:
            print(derive_pure(**args))
        except subprocess.CalledProcessError as exc:
            print(exc.stderr or str(exc), file=sys.stderr)
            return 1
        except (OSError, RuntimeError, ValueError, zipfile.BadZipFile) as exc:
            print(exc, file=sys.stderr)
            return 1
        return 0

    errors = verify(**args)
    for error in errors:
        print(error, file=sys.stderr)
    if not errors:
        print("Wheel set verified.")
    return int(bool(errors))


if __name__ == "__main__":
    sys.exit(main())
