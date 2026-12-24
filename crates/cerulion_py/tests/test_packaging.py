import ast
import re
import subprocess
import sys
from importlib.metadata import version
from importlib.util import find_spec
from pathlib import Path
from shutil import copyfile
from textwrap import dedent

try:
    import tomllib
except ModuleNotFoundError:  # Python 3.10
    tomllib = None  # type: ignore[assignment]

import pytest

import cerulion
from cerulion._version import _normalize_cargo_version

CRATE_DIR = Path(__file__).resolve().parents[1]
ROOT_DIR = CRATE_DIR.parents[1]


def _run_python(code, cwd):
    result = subprocess.run(
        [sys.executable, "-c", dedent(code)],
        cwd=cwd,
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert result.returncode == 0, result.stderr


def test_version_single_source():
    cargo_text = (CRATE_DIR / "Cargo.toml").read_text(encoding="utf-8")
    pyproject_text = (CRATE_DIR / "pyproject.toml").read_text(encoding="utf-8")
    if tomllib is not None:
        cargo_version = tomllib.loads(cargo_text)["package"]["version"]
        project = tomllib.loads(pyproject_text)["project"]
        assert project["dynamic"] == ["version"]
        assert "version" not in project
    else:
        match = re.search(r'^version\s*=\s*"([^"]+)"', cargo_text, re.MULTILINE)
        assert match is not None
        cargo_version = match.group(1)
        assert 'dynamic = ["version"]' in pyproject_text
        assert not re.search(r'^version\s*=', pyproject_text, re.MULTILINE)
    expected_version = _normalize_cargo_version(cargo_version)
    assert cerulion.__version__ == cerulion.rcp.CLIENT_VERSION == version("cerulion") == expected_version


def test_source_checkout_uses_cargo_version_before_installed_metadata(tmp_path):
    crate = tmp_path / "cerulion_py"
    package = crate / "python" / "cerulion"
    package.mkdir(parents=True)
    for name in ("__init__.py", "_version.py", "rcp.py", "so101.py"):
        copyfile(CRATE_DIR / "python" / "cerulion" / name, package / name)
    (crate / "Cargo.toml").write_text(
        '[package]\nname = "cerulion_py"\nversion = "999.0.0-rc.1"\n', encoding="utf-8",
    )
    _run_python(
        """
        from importlib.metadata import version

        import cerulion

        assert version("cerulion") != "999.0.0rc1"
        assert cerulion.__version__ == cerulion.rcp.CLIENT_VERSION == "999.0.0rc1"
        """,
        package.parent,
    )


def test_rcp_import_does_not_load_native_or_numpy(tmp_path):
    _run_python(
        """
        import sys

        from cerulion.rcp import RcpClient

        assert RcpClient.__name__ == "RcpClient"
        assert "numpy" not in sys.modules
        assert not {
            "cerulion._native", "cerulion._api", "cerulion._bag",
            "cerulion._node", "cerulion._typed", "cerulion.msgs",
        }.intersection(sys.modules)
        """,
        tmp_path,
    )


def test_pure_mode_native_access_hints_and_preserves_hasattr(tmp_path):
    _run_python(
        """
        import sys

        sys.modules["cerulion._native"] = None
        import cerulion

        assert not hasattr(cerulion, "connect")
        for name, has_hint in [("connect", True), ("conect", False)]:
            try:
                getattr(cerulion, name)
            except AttributeError as exc:
                assert ("cerulion.rcp.RcpClient" in str(exc)) == has_hint
                assert ("docs/python.md#install" in str(exc)) == has_hint
            else:
                raise AssertionError(f"{name} should be unavailable")

        exports = {}
        exec("from cerulion import *", exports)
        assert exports.pop("__builtins__")
        assert set(exports) == {
            "__version__", *cerulion._RCP_EXPORTS, *cerulion._SO101_EXPORTS,
        }
        assert exports["RcpClient"] is cerulion.rcp.RcpClient
        assert "connect" not in dir(cerulion)
        assert not {"TYPE_CHECKING", "find_spec", "import_module"}.intersection(dir(cerulion))
        """,
        tmp_path,
    )


def test_native_without_numpy_allows_rcp_and_hints_numpy(tmp_path):
    if find_spec("cerulion._native") is None:
        pytest.skip("no native extension")
    _run_python(
        """
        import sys

        sys.modules["numpy"] = None
        from cerulion.rcp import RcpClient
        import cerulion

        assert cerulion.RcpClient is RcpClient
        assert "connect" in dir(cerulion)
        try:
            cerulion.connect
        except ModuleNotFoundError as exc:
            assert exc.name == "numpy"
            assert "python -m pip install 'numpy>=1.26'" in str(exc)
        else:
            raise AssertionError("Native client access must ask for NumPy")
        """,
        tmp_path,
    )


def test_init_pyi_matches_runtime_exports(tmp_path):
    stub = Path(cerulion.__file__).with_suffix(".pyi")
    if find_spec("cerulion._native") is None and not stub.is_file():
        pytest.skip("no native typing stub")
    tree = ast.parse(stub.read_text(encoding="utf-8"), filename=str(stub))
    declared = {
        alias.asname: (node.module, alias.name)
        for node in tree.body
        if isinstance(node, ast.ImportFrom)
        for alias in node.names
        if alias.asname == alias.name
    }
    expected = {
        name: (module, attr) if attr is not None else ("cerulion", name)
        for name, (module, attr) in cerulion._NATIVE_EXPORTS.items()
    }
    expected.update({name: ("cerulion.rcp", name) for name in cerulion._RCP_EXPORTS if name != "rcp"})
    expected.update({name: ("cerulion.so101", name) for name in cerulion._SO101_EXPORTS if name != "so101"})
    expected.update({
        "rcp": ("cerulion", "rcp"),
        "so101": ("cerulion", "so101"),
        "__version__": ("cerulion._version", "__version__"),
        "_Runtime": ("cerulion._node", "_Runtime"),
    })
    assert declared == expected

    if find_spec("cerulion._native") is not None:
        _run_python(
            """
            import cerulion
            from cerulion import *
            from cerulion._node import _Runtime

            assert cerulion._Runtime is _Runtime
            assert "_Runtime" not in cerulion.__all__
            assert connect is cerulion.connect
            assert msgs is cerulion.msgs
            """,
            tmp_path,
        )


def test_license_copies_match_repo_origins():
    assert (CRATE_DIR / "LICENSE").read_bytes() == (ROOT_DIR / "LICENSE").read_bytes()
    for name in ("NOTICE", "LICENSE-APACHE", "LICENSE-BSD-3-CLAUSE"):
        assert (CRATE_DIR / name).read_bytes() == (ROOT_DIR / "docs/legal" / name).read_bytes()
