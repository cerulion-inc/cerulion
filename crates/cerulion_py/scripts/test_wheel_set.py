from __future__ import annotations

import subprocess
import sys
import zipfile
from pathlib import Path

import pytest

from wheel_set import EXPECTED_NATIVE_TAGS, PORTABLE_FILES, PURE_TAG, derive_pure, verify

VERSION = "1.2.3"
INFO = f"cerulion-{VERSION}.dist-info"
LINUX_X64 = "cp311-abi3-manylinux_2_28_x86_64"
MAC_ARM64 = "cp311-abi3-macosx_11_0_arm64"
INVENTORY = "THIRD-PARTY-LICENSES.md"
LICENSES = {
    "LICENSE": "LICENSE",
    "NOTICE": "docs/legal/NOTICE",
    "LICENSE-APACHE": "docs/legal/LICENSE-APACHE",
    "LICENSE-BSD-3-CLAUSE": "docs/legal/LICENSE-BSD-3-CLAUSE",
    INVENTORY: None,
}
MARKER = (
    'implementation_name == "cpython" and ((sys_platform == "linux" and '
    '(platform_machine == "x86_64" or platform_machine == "aarch64")) or '
    '(sys_platform == "darwin" and platform_machine == "arm64"))'
)
METADATA = (
    f"Metadata-Version: 2.4\nName: cerulion\nVersion: {VERSION}\n"
    "Description-Content-Type: text/markdown\n"
    "Requires-Python: >=3.11\n"
    f"Requires-Dist: numpy>=1.26; {MARKER}\n"
    "License-Expression: AGPL-3.0-only\n"
    + "".join(f"License-File: {name}\n" for name in LICENSES)
    + "".join(
        f"Project-URL: {label}, https://example.com/{label.lower()}\n"
        for label in ("Homepage", "Documentation", "Repository", "Issues")
    )
    + "\n# Cerulion\n"
).encode()


def _pack(tmp, tag, files):
    stage = tmp / "stage"
    stage.mkdir()
    for name, content in files.items():
        path = stage / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(content)
    out = tmp / "dist"
    out.mkdir()
    proc = subprocess.run(
        [sys.executable, "-m", "wheel", "pack", str(stage), "--dest-dir", str(out)],
        capture_output=True, text=True,
    )
    assert proc.returncode == 0, proc.stderr
    path = out / f"cerulion-{VERSION}-{tag}.whl"
    assert sorted(out.iterdir()) == [path]
    return path


def _archive(path):
    with zipfile.ZipFile(path) as archive:
        return {name: archive.read(name) for name in archive.namelist()}


def _rewrite(path, files):
    with zipfile.ZipFile(path, "w") as archive:
        for name, content in files.items():
            archive.writestr(name, content)


@pytest.fixture(scope="module")
def release(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("wheel-set")
    root = tmp / "repo"
    crate = root / "crates/cerulion_py"
    crate.mkdir(parents=True)
    (crate / "Cargo.toml").write_text(f'[package]\nversion = "{VERSION}"\n', encoding="utf-8")
    files = {name: f"# {Path(name).name}\n".encode() for name in PORTABLE_FILES}
    for name, origin in LICENSES.items():
        data = f"{name}\n".encode()
        files[f"{INFO}/licenses/{name}"] = data
        if origin is not None:
            path = root / origin
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)
    files[f"{INFO}/METADATA"] = METADATA
    files["cerulion/__init__.pyi"] = b""
    files[f"{INFO}/sboms/cargo.cdx.json"] = b"{}"

    artifacts = tmp / "artifacts"
    artifacts.mkdir()
    for tag in sorted(EXPECTED_NATIVE_TAGS):
        stage = tmp / tag
        stage.mkdir()
        native = files | {
            f"{INFO}/WHEEL": f"Wheel-Version: 1.0\nRoot-Is-Purelib: false\nTag: {tag}\n".encode(),
            "cerulion/_native.abi3.so": tag.encode(),
        }
        _pack(stage, tag, native).rename(artifacts / f"cerulion-{VERSION}-{tag}.whl")
    derive_pure(artifacts / f"cerulion-{VERSION}-{LINUX_X64}.whl", artifacts)
    return root, crate, artifacts


@pytest.fixture
def wheel_set(tmp_path, release):
    root, crate, artifacts = release
    dist = tmp_path / "release"
    dist.mkdir()
    for wheel in artifacts.iterdir():
        (dist / wheel.name).write_bytes(wheel.read_bytes())

    def check(**options):
        return verify(
            dist, root_dir=root, crate_dir=crate,
            **({"require_third_party_inventory": True, "skip_pip_probes": True} | options),
        )

    return dist, check


def _wheel(dist, tag):
    return dist / f"cerulion-{VERSION}-{tag}.whl"


def test_derive_projects_only_portable_files_and_copies_metadata(wheel_set):
    dist, check = wheel_set
    native = _archive(_wheel(dist, LINUX_X64))
    pure = _archive(_wheel(dist, PURE_TAG))
    assert set(pure) == set(PORTABLE_FILES) | {
        f"{INFO}/METADATA", f"{INFO}/WHEEL", f"{INFO}/RECORD",
        *(f"{INFO}/licenses/{name}" for name in LICENSES),
    }
    assert pure[f"{INFO}/METADATA"] == native[f"{INFO}/METADATA"]
    assert all(pure[name] == native[name] for name in PORTABLE_FILES)
    assert check() == []


def test_derive_respects_source_date_epoch(tmp_path, wheel_set, monkeypatch):
    dist, _ = wheel_set
    monkeypatch.setenv("SOURCE_DATE_EPOCH", "1700000000")
    native = _wheel(dist, LINUX_X64)
    first = derive_pure(native, tmp_path / "first")
    second = derive_pure(native, tmp_path / "second")
    assert first.read_bytes() == second.read_bytes()
    with zipfile.ZipFile(first) as archive:
        assert {member.date_time for member in archive.infolist()} == {(2023, 11, 14, 22, 13, 20)}


@pytest.mark.parametrize(
    ("fault", "message"),
    [
        ("missing portable", "missing portable file"),
        ("duplicate", "duplicate wheel path"),
        ("unsafe", "unsafe wheel path"),
        ("multiple dist-info", "expected one"),
        ("binary license", "invalid license file type"),
    ],
)
def test_derive_rejects_invalid_input_without_writing(tmp_path, wheel_set, fault, message):
    dist, _ = wheel_set
    native = _wheel(dist, LINUX_X64)
    files = _archive(native)
    if fault == "missing portable":
        del files["cerulion/rcp.py"]
    elif fault == "unsafe":
        files["../rcp.py"] = b""
    elif fault == "multiple dist-info":
        files["other-1.0.dist-info/METADATA"] = b""
    elif fault == "binary license":
        files[f"{INFO}/METADATA"] = METADATA.replace(b"License-File: LICENSE\n", b"License-File: license.dll\n")
    _rewrite(native, files)
    if fault == "duplicate":
        with pytest.warns(UserWarning, match="Duplicate name"), zipfile.ZipFile(native, "a") as archive:
            archive.writestr("cerulion/rcp.py", b"")
    out = tmp_path / "out"
    with pytest.raises(ValueError, match=message):
        derive_pure(native, out)
    assert not out.exists()


def test_verify_reports_multiple_failures(wheel_set):
    dist, check = wheel_set
    (dist / "cerulion-1.2.3.tar.gz").touch()
    _wheel(dist, MAC_ARM64).unlink()
    text = "\n".join(check(expect_version="9.9.9"))
    assert "unexpected release file: cerulion-1.2.3.tar.gz" in text
    assert "unexpected wheel tag set" in text
    assert "release tag version 9.9.9 does not match Cargo version" in text


def test_partial_native_mode_still_requires_a_native_and_pure_wheel(wheel_set):
    dist, check = wheel_set
    for tag in EXPECTED_NATIVE_TAGS - {MAC_ARM64}:
        _wheel(dist, tag).unlink()
    assert any("unexpected wheel tag set" in error for error in check())
    assert check(allow_partial_native=True) == []
    _wheel(dist, MAC_ARM64).unlink()
    assert any("unexpected wheel tag set" in error for error in check(allow_partial_native=True))


@pytest.mark.parametrize(
    ("rename", "message"),
    [
        ("other-1.2.3-py3-none-any.whl", "expected distribution cerulion"),
        ("cerulion-9.9.9-py3-none-any.whl", "wheel version 9.9.9 does not match Cargo version"),
        ("cerulion-1.2.3-1-py3-none-any.whl", "no build number"),
        ("cerulion-1.2.3-cp311.cp312-abi3-manylinux_2_28_x86_64.whl", "one wheel tag"),
        ("cerulion-1.2.3-cp311-abi3-manylinux_2_29_x86_64.whl", "no NumPy marker environment"),
    ],
)
def test_verify_rejects_bad_wheel_name_and_tag(wheel_set, rename, message):
    dist, check = wheel_set
    wheel = _wheel(dist, PURE_TAG)
    if "9.9.9" in rename:
        files = {name.replace(INFO, "cerulion-9.9.9.dist-info"): data for name, data in _archive(wheel).items()}
        _rewrite(wheel, files)
    wheel.rename(dist / rename)
    assert any(message in error for error in check())


@pytest.mark.parametrize(
    ("tag", "name", "before", "after", "message"),
    [
        (PURE_TAG, f"{INFO}/METADATA", b"Requires-Python: >=3.11", b"Requires-Python: >=3.10", "Requires-Python must be >=3.11"),
        (PURE_TAG, f"{INFO}/METADATA", b"\n\n# Cerulion", b"\nRequires-Dist: requests>=2\n\n# Cerulion", "METADATA must declare only one conditional numpy>=1.26 requirement"),
        (PURE_TAG, f"{INFO}/METADATA", b"# Cerulion", b"# RCP", "METADATA differs"),
        (PURE_TAG, f"{INFO}/METADATA", b"# Cerulion\n", b"", "non-empty Markdown description"),
        (PURE_TAG, f"{INFO}/METADATA", b"text/markdown", b"text/plain", "non-empty Markdown description"),
        (PURE_TAG, f"{INFO}/METADATA", b"Project-URL: Issues", b"Project-URL: Tracker", "missing Project-URL labels: Issues"),
        (PURE_TAG, f"{INFO}/METADATA", b"License-Expression: AGPL-3.0-only", b"License-Expression: MIT", "License-Expression must be AGPL-3.0-only"),
        (PURE_TAG, f"{INFO}/METADATA", b"\n\n# Cerulion", b"\nClassifier: License :: Other\n\n# Cerulion", "legacy License :: classifiers"),
        (PURE_TAG, f"{INFO}/WHEEL", b"Root-Is-Purelib: true", b"Root-Is-Purelib: false", "WHEEL Root-Is-Purelib"),
        (MAC_ARM64, f"{INFO}/WHEEL", b"Root-Is-Purelib: false", b"Root-Is-Purelib: true", "WHEEL Root-Is-Purelib"),
        (PURE_TAG, f"{INFO}/WHEEL", b"Tag: py3-none-any", b"Tag: cp311-none-any", "WHEEL Tag"),
        (MAC_ARM64, f"{INFO}/METADATA", b'== "arm64"', b'== "x86_64"', "NumPy marker must be True"),
        (MAC_ARM64, f"{INFO}/METADATA", b'implementation_name == "cpython"', b'implementation_name != "cpython"', "NumPy marker must be False"),
        (PURE_TAG, f"{INFO}/licenses/LICENSE", b"LICENSE", b"changed", "differs from the repository copy"),
        (MAC_ARM64, f"{INFO}/licenses/{INVENTORY}", INVENTORY.encode(), b"", f"missing or empty {INVENTORY}"),
        (MAC_ARM64, "cerulion/rcp.py", b"# rcp.py", b"# changed", "non-binary cerulion/ files differ"),
        (PURE_TAG, "cerulion/rcp.py", b"# rcp.py", b"# changed", "portable file differs from native wheel"),
    ],
)
def test_verify_rejects_changed_member(wheel_set, tag, name, before, after, message):
    dist, check = wheel_set
    wheel = _wheel(dist, tag)
    files = _archive(wheel)
    assert before in files[name]
    files[name] = files[name].replace(before, after, 1)
    _rewrite(wheel, files)
    errors = check()
    assert any(message in error for error in errors)
    assert any(f"RECORD hash or size mismatch: {name}" in error for error in errors)


@pytest.mark.parametrize(
    ("tag", "member", "add", "message"),
    [
        (PURE_TAG, f"{INFO}/licenses/NOTICE", False, "missing License-File: NOTICE"),
        (MAC_ARM64, f"{INFO}/licenses/EXTRA", True, "undeclared license file: EXTRA"),
        (PURE_TAG, "cerulion/extra.so", True, "pure wheel contains a binary or SBOM"),
        (PURE_TAG, f"{INFO}/sboms/cargo.cdx.json", True, "pure wheel contains a binary or SBOM"),
        (PURE_TAG, "cerulion/__init__.pyi", True, "unexpected pure wheel member"),
        (MAC_ARM64, "cerulion/_native.abi3.so", False, "expected one cerulion/_native extension, got 0"),
        (MAC_ARM64, "cerulion/_native.extra.so", True, "expected one cerulion/_native extension, got 2"),
    ],
)
def test_verify_rejects_wrong_member_set(wheel_set, tag, member, add, message):
    dist, check = wheel_set
    wheel = _wheel(dist, tag)
    files = _archive(wheel)
    if add:
        files[member] = b"unexpected"
    else:
        del files[member]
    _rewrite(wheel, files)
    errors = check()
    assert any(message in error for error in errors)
    record_error = "RECORD does not list" if add else "RECORD lists a missing file"
    assert any(f"{record_error}: {member}" in error for error in errors)


def test_pip_probes_select_expected_wheels(wheel_set):
    _, check = wheel_set
    assert check(skip_pip_probes=False) == []


def test_pip_probes_detect_incompatible_requires_python(wheel_set):
    dist, check = wheel_set
    native = _wheel(dist, LINUX_X64)
    files = _archive(native)
    files[f"{INFO}/METADATA"] = METADATA.replace(b"Requires-Python: >=3.11", b"Requires-Python: >=3.13")
    _rewrite(native, files)
    assert any(
        "pip selection for manylinux_2_28_x86_64/cp311/cp311" in error
        and "requires a different Python" in error
        for error in check(skip_pip_probes=False)
    )


def test_verify_accepts_cargo_semver_prerelease_matching_pep440_wheel(tmp_path, release):
    root, _, _ = release
    crate = tmp_path / "crate"
    crate.mkdir()
    (crate / "Cargo.toml").write_text('[package]\nversion = "0.2.0-rc.1"\n', encoding="utf-8")
    ver = "0.2.0rc1"
    info = f"cerulion-{ver}.dist-info"
    metadata = METADATA.replace(f"Version: {VERSION}\n".encode(), f"Version: {ver}\n".encode())
    files = {name: f"# {Path(name).name}\n".encode() for name in PORTABLE_FILES}
    for name in LICENSES:
        files[f"{info}/licenses/{name}"] = f"{name}\n".encode()
    files[f"{info}/METADATA"] = metadata
    dist = tmp_path / "dist"
    dist.mkdir()
    native = files | {
        f"{info}/WHEEL": f"Wheel-Version: 1.0\nRoot-Is-Purelib: false\nTag: {MAC_ARM64}\n".encode(),
        "cerulion/_native.abi3.so": b"native",
    }
    stage = tmp_path / "stage"
    stage.mkdir()
    for name, content in native.items():
        path = stage / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(content)
    proc = subprocess.run(
        [sys.executable, "-m", "wheel", "pack", str(stage), "--dest-dir", str(dist)],
        capture_output=True, text=True,
    )
    assert proc.returncode == 0, proc.stderr
    derive_pure(dist / f"cerulion-{ver}-{MAC_ARM64}.whl", dist)
    assert verify(
        dist,
        crate_dir=crate,
        root_dir=root,
        expect_version="0.2.0-rc.1",
        require_third_party_inventory=True,
        skip_pip_probes=True,
        allow_partial_native=True,
    ) == []
    assert verify(
        dist,
        crate_dir=crate,
        root_dir=root,
        expect_version="0.2.0rc1",
        require_third_party_inventory=True,
        skip_pip_probes=True,
        allow_partial_native=True,
    ) == []
