import ctypes
import os
import re
import struct
import subprocess
import sys

import cerulion
import pytest

FIXTURE_ENV = "CERULION_PY_FIXTURE"
DEFAULT_FIXTURE = os.path.abspath(
    os.path.join(os.path.dirname(__file__), "..", "target", "release", "cerulion_py_fixture")
)


# mach/vm_region.h: VM_REGION_EXTENDED_INFO and the share modes of a mapping
# backed by a shared memory object (SM_SHARED, SM_TRUESHARED,
# SM_SHARED_ALIASED); a private copy is SM_PRIVATE, SM_COW or SM_EMPTY.
_VM_REGION_EXTENDED_INFO = 13
_SHARED_MODES = frozenset((4, 5, 7))


class _VmRegionExtendedInfo(ctypes.Structure):
    _fields_ = [
        ("protection", ctypes.c_int),
        ("user_tag", ctypes.c_uint),
        ("pages_resident", ctypes.c_uint),
        ("pages_shared_now_private", ctypes.c_uint),
        ("pages_swapped_out", ctypes.c_uint),
        ("pages_dirtied", ctypes.c_uint),
        ("ref_count", ctypes.c_uint),
        ("shadow_depth", ctypes.c_ushort),
        ("external_pager", ctypes.c_ubyte),
        ("share_mode", ctypes.c_ubyte),
        ("pages_reusable", ctypes.c_uint),
    ]


def macos_shared_mapping(ptr):
    """True when ``ptr`` lies in a shared-memory mapping (macOS only).

    Asks the kernel for the region containing ``ptr`` with
    ``mach_vm_region``; a receive that copied into process heap reports a
    private share mode instead."""
    assert sys.platform == "darwin", "macos_shared_mapping is macOS-only"
    libc = ctypes.CDLL(None)
    task = ctypes.c_uint32.in_dll(libc, "mach_task_self_")
    address = ctypes.c_uint64(ptr)
    size = ctypes.c_uint64(0)
    info = _VmRegionExtendedInfo()
    count = ctypes.c_uint32(ctypes.sizeof(info) // 4)
    object_name = ctypes.c_uint32(0)
    kr = libc.mach_vm_region(
        task,
        ctypes.byref(address),
        ctypes.byref(size),
        ctypes.c_int(_VM_REGION_EXTENDED_INFO),
        ctypes.byref(info),
        ctypes.byref(count),
        ctypes.byref(object_name),
    )
    assert kr == 0, f"mach_vm_region failed: {kr}"
    if not address.value <= ptr < address.value + size.value:
        return False
    return info.share_mode in _SHARED_MODES


def unique_topic(name):
    return f"/cerulion_py/{name}/{os.getpid()}"


def pattern(size, i):
    """Body byte formula shared with the Rust fixture: byte k = (k*7 + 3 + i*11) & 0xFF."""
    return bytes(((k * 7 + 3 + i * 11) & 0xFF) for k in range(size))


def fnv1a64(data):
    h = 0xCBF29CE484222325
    for b in data:
        h = ((h ^ b) * 0x100000001B3) & 0xFFFFFFFFFFFFFFFF
    return h


def shm_mappings():
    """[start, end) ranges of /dev/shm/iox2_ mappings (data segments, not [anon shmem])."""
    ranges = []
    with open("/proc/self/maps") as f:
        for line in f:
            if "iox2_" not in line:
                continue
            match = re.match(r"([0-9a-f]+)-([0-9a-f]+)", line)
            if match:
                ranges.append((int(match.group(1), 16), int(match.group(2), 16)))
    return ranges


def expected_header_bytes(schema_hash, total_size, sequence, timestamp_ns):
    """40-byte wire header: <QIIIIQQ. Offset table offset/count are zero for raw frames,
    and the step tag (the last eight bytes) is zero: untagged."""
    return struct.pack("<QIIIIQQ", schema_hash, total_size, 0, 0, sequence, timestamp_ns, 0)


def spawn_fixture(fixture_bin, args, stdin=None):
    """Start the fixture; `stdin=subprocess.PIPE` for a mode driven by stdin lines."""
    return subprocess.Popen(
        [fixture_bin, *args],
        stdin=stdin,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )


def wait_ready(proc, timeout=15):
    """Read the fixture's READY line. Fails the test on death or timeout instead of hanging."""
    import selectors

    sel = selectors.DefaultSelector()
    sel.register(proc.stdout, selectors.EVENT_READ)
    try:
        if not sel.select(timeout):
            proc.kill()
            pytest.fail(f"fixture did not print READY within {timeout}s: {proc.stderr.read()}")
        line = proc.stdout.readline().strip()
        if line != "READY":
            proc.kill()
            pytest.fail(f"expected READY, got {line!r}: {proc.stderr.read()}")
    finally:
        sel.close()


def finish_proc(proc, timeout=30):
    """Close the fixture input, reap the child, and report any failure."""
    if proc.stdin is not None:
        try:
            proc.stdin.close()
        except OSError:
            pass
    try:
        proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()
        pytest.fail(f"fixture did not exit within {timeout}s: {proc.stderr.read()}")
    if proc.returncode != 0:
        pytest.fail(
            f"fixture exited with {proc.returncode}:\nstderr: {proc.stderr.read()}\n"
            f"stdout: {proc.stdout.read()}"
        )


@pytest.fixture(scope="session")
def session():
    return cerulion.connect()


@pytest.fixture(scope="session")
def fixture_bin():
    env = os.environ.get(FIXTURE_ENV)
    if env:
        if not os.path.isfile(env):
            pytest.fail(
                f"{FIXTURE_ENV}={env} does not exist. Build it with: "
                "cargo build --release -p cerulion_py_fixtures (inside crates/cerulion_py/)"
            )
        return os.path.abspath(env)
    if os.path.isfile(DEFAULT_FIXTURE):
        return DEFAULT_FIXTURE
    pytest.skip(
        f"cerulion_py_fixture not found at {DEFAULT_FIXTURE} and {FIXTURE_ENV} unset. "
        "Build it with: cargo build --release -p cerulion_py_fixtures"
    )


class VoidTry(Exception):
    """A pause hit the test itself, so this try proves nothing either way."""


def fastest_of(measure, limit, tries=3):
    """Return the fastest seconds of up to ``tries`` runs of ``measure``.

    Stops at the first run under ``limit``. A machine that stops for a while
    slows one run; a product that is really slow misses ``limit`` in every
    run. ``measure`` returns seconds, makes its own lower-bound and result
    assertions on every run, and builds fresh inputs each time. It raises
    `VoidTry` when the pause hit the test rather than the product."""
    best = None
    last_void = None
    for _ in range(tries):
        try:
            elapsed = measure()
        except VoidTry as void:
            last_void = void
            continue
        best = elapsed if best is None else min(best, elapsed)
        if best < limit:
            break
    if best is None:
        pytest.fail(f"every one of {tries} tries was void: {last_void}")
    return best


def retry_void(attempt, tries=3):
    """Run ``attempt`` until it does not raise `VoidTry`; return its result.

    For a check with no clock to take the fastest of: only a try that
    raised `VoidTry` repeats, and every other failure ends the test."""
    last_void = None
    for _ in range(tries):
        try:
            return attempt()
        except VoidTry as void:
            last_void = void
    pytest.fail(f"every one of {tries} tries was void: {last_void}")
