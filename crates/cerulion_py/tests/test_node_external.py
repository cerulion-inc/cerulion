import json
import os
from dataclasses import FrozenInstanceError

import pytest

import cerulion


def test_external_declaration_emits_the_native_policy_shape():
    @cerulion.node(external=True)
    class Driver:
        inp = cerulion.input("geometry_msgs/Vector3")

        def external_source(self):
            return cerulion.ExternalSource.host_driven()

        def tick(self):
            pass

    document = json.loads(getattr(Driver, "__cerulion_info__")(cerulion.SchemaSet.builtins()))
    assert document["policy"] == {"external": True}
    assert not document["inputs"][0].get("trigger", False)
    host_spec = json.loads(getattr(Driver, "__cerulion_host_spec__")())
    assert host_spec["external"] is True


@pytest.mark.parametrize(
    "conflict",
    [
        {"period_ms": 1},
        {"trigger": "inp"},
        {"sync_window_ms": 1},
        {"unbounded_sync": True},
    ],
)
def test_external_refuses_a_second_policy(conflict):
    with pytest.raises(TypeError, match="exactly one scheduling policy"):
        cerulion.node(external=True, **conflict)


def test_external_refuses_trigger_inputs():
    with pytest.raises(TypeError, match=r"input\(trigger=True\).*external=True"):
        @cerulion.node(external=True)
        class BadInput:
            inp = cerulion.input("geometry_msgs/Vector3", trigger=True)

            def external_source(self):
                return cerulion.ExternalSource.host_driven()

            def tick(self):
                pass


def test_external_requires_a_hook():
    with pytest.raises(TypeError, match="must define external_source"):
        @cerulion.node(external=True)
        class MissingHook:
            def tick(self):
                pass


def test_periodic_node_refuses_external_source_hook():
    with pytest.raises(TypeError, match="only valid on an external=True node"):
        @cerulion.node(period_ms=1)
        class Periodic:
            def external_source(self):
                return cerulion.ExternalSource.host_driven()

            def tick(self):
                pass


def test_external_source_is_frozen_and_device_accepts_fileno():
    read_fd, write_fd = os.pipe()
    with os.fdopen(read_fd, "rb") as reader:
        try:
            source = cerulion.ExternalSource.device_fd(reader)
            assert source == cerulion.ExternalSource.device_fd(read_fd)
            assert (source.kind, source.fd) == ("device_fd", read_fd)
            with pytest.raises(FrozenInstanceError):
                setattr(source, "fd", -1)
            assert cerulion.ExternalSource.doorbell_fd(read_fd).kind == "doorbell_fd"
        finally:
            os.close(write_fd)
    assert cerulion.ExternalSource.host_driven().fd == -1


@pytest.mark.parametrize("constructor", [cerulion.ExternalSource.device_fd, cerulion.ExternalSource.doorbell_fd])
def test_external_source_refuses_invalid_fds(constructor):
    with pytest.raises(TypeError, match="fd must be an int"):
        constructor(True)
    with pytest.raises(ValueError, match="fd must be in"):
        constructor(-1)


def test_device_fileno_result_must_be_a_valid_fd():
    class Closed:
        def fileno(self):
            return -1

    with pytest.raises(ValueError, match="fd must be in"):
        cerulion.ExternalSource.device_fd(Closed())


def test_runtime_checks_hook_return_before_crossing_the_abi():
    @cerulion.node(external=True)
    class WrongReturn:
        def tick(self):
            pass

        def external_source(self):
            return ("host_driven", -1)

    runtime = cerulion._Runtime(WrongReturn, None, cerulion.SchemaSet.builtins())
    with pytest.raises(TypeError, match=r"must return an ExternalSource"):
        runtime.external_source()



def test_runtime_returns_the_host_driven_descriptor():
    @cerulion.node(external=True)
    class Driven:
        def tick(self):
            pass

        def external_source(self):
            return cerulion.ExternalSource.host_driven()

    runtime = cerulion._Runtime(Driven, None, cerulion.SchemaSet.builtins())
    assert runtime.external_source() == ("host_driven", -1)


def test_external_source_device_fd_keeps_file_owner_alive_across_hook_return():
    read_fd, write_fd = os.pipe()
    try:
        @cerulion.node(external=True)
        class FileOwner:
            def tick(self):
                pass

            def external_source(self):
                reader = os.fdopen(read_fd, "rb", buffering=0)
                return cerulion.ExternalSource.device_fd(reader)

        runtime = cerulion._Runtime(FileOwner, None, cerulion.SchemaSet.builtins())
        kind, fd = runtime.external_source()
        assert (kind, fd) == ("device_fd", read_fd)
        os.write(write_fd, b"\x5a")
        assert os.read(fd, 1) == b"\x5a"
    finally:
        os.close(write_fd)


def test_external_decorator_accepts_inherited_hook_and_rejects_bad_hook_kinds():
    class Base:
        def external_source(self):
            return cerulion.ExternalSource.host_driven()

    @cerulion.node(external=True)
    class Inherited(Base):
        def tick(self):
            pass

    runtime = cerulion._Runtime(Inherited, None, cerulion.SchemaSet.builtins())
    assert runtime.external_source() == ("host_driven", -1)

    with pytest.raises(TypeError, match="external_source"):
        @cerulion.node(external=True)
        class AsyncHook:
            async def external_source(self):
                return cerulion.ExternalSource.host_driven()

            def tick(self):
                pass

    with pytest.raises(TypeError, match="external_source"):
        @cerulion.node(external=True)
        class StaticHook:
            @staticmethod
            def external_source():
                return cerulion.ExternalSource.host_driven()

            def tick(self):
                pass

    with pytest.raises(TypeError, match="external_source"):
        @cerulion.node(external=True)
        class PropertyHook:
            @property
            def external_source(self):
                return cerulion.ExternalSource.host_driven()

            def tick(self):
                pass

    with pytest.raises(TypeError, match="external_source"):
        @cerulion.node(external=True)
        class ExtraArgHook:
            def external_source(self, extra):
                return cerulion.ExternalSource.host_driven()

            def tick(self):
                pass


def test_raw_ingress_create_publisher_and_typed_publish_with_fake_host():
    from cerulion._external import RawIngress
    from cerulion.msgs.geometry_msgs import Vector3

    class FakeHostPublisher:
        def __init__(self, topic, schema_hash, max_slice_len, full_queue):
            self.args = (topic, schema_hash, max_slice_len, full_queue)
            self.frames = []
            self.open = True
            self.egress = False

        def ensure_open(self):
            if not self.open:
                raise RuntimeError("raw publisher is closed")

        def publish_raw(self, frame: bytes) -> int:
            self.ensure_open()
            self.frames.append(frame)
            return 1

        def register_egress(self) -> None:
            self.ensure_open()
            self.egress = True

        def close(self) -> None:
            self.open = False

    class FakeHostIngress:
        def __init__(self):
            self.created = []

        def create_publisher(self, topic, schema_hash, max_slice_len, full_queue):
            pub = FakeHostPublisher(topic, schema_hash, max_slice_len, full_queue)
            self.created.append(pub)
            return pub

    schemas = cerulion.SchemaSet.builtins()
    host = FakeHostIngress()
    ingress = RawIngress(host, schemas, lambda: 1234)

    with pytest.raises(TypeError, match="exactly one of schema or schema_hash"):
        ingress.create_publisher("/t")
    with pytest.raises(TypeError, match="exactly one of schema or schema_hash"):
        ingress.create_publisher("/t", Vector3, schema_hash=1)
    with pytest.raises(TypeError, match="schemas requires schema"):
        ingress.create_publisher("/t", schema_hash=1, schemas=schemas, max_slice_len=64)
    with pytest.raises(TypeError, match="max_slice_len is required"):
        ingress.create_publisher("/t", schema_hash=1)
    with pytest.raises(ValueError, match="schema_hash must be in"):
        ingress.create_publisher("/t", schema_hash=1 << 64, max_slice_len=64)
    with pytest.raises(ValueError, match="complete 64-byte frame"):
        ingress.create_publisher("/t", Vector3, max_slice_len=63)
    with pytest.raises(ValueError, match="complete 40-byte frame"):
        ingress.create_publisher("/t", schema_hash=1, max_slice_len=39)

    pub = ingress.create_publisher("/t/vec", Vector3, full_queue="discard")
    assert host.created[0].args == ("/t/vec", Vector3.__cerulion_schema_hash__, 64, "discard")
    assert pub.publish({"x": 1.0, "y": 2.0, "z": 3.0}) == 1
    assert pub.publish({"x": 4.0, "y": 5.0, "z": 6.0}, sequence=0xFFFFFFFF, timestamp_ns=99) == 1
    assert pub.publish({"x": 7.0, "y": 8.0, "z": 9.0}) == 1
    pub.register_egress()
    assert host.created[0].egress is True

    import struct

    seqs = [struct.unpack_from("<I", f, 20)[0] for f in host.created[0].frames]
    stamps = [struct.unpack_from("<Q", f, 24)[0] for f in host.created[0].frames]
    assert seqs == [0, 0xFFFFFFFF, 0]
    assert stamps == [1234, 99, 1234]

    pub.close()
    pub.close()
    with pytest.raises(RuntimeError, match="raw publisher is closed"):
        pub.publish({"x": 0.0, "y": 0.0, "z": 0.0})


def test_shutdown_releases_external_source_owner_without_gc():
    import gc
    import weakref
    from cerulion._node import _Runtime

    class _DeviceHandle:
        def __init__(self, fd: int):
            self._fd = fd
            self.closed = False

        def fileno(self) -> int:
            return self._fd

        def close(self) -> None:
            self.closed = True

    @cerulion.node(external=True)
    class Driver:
        def external_source(self):
            handle = _DeviceHandle(19)
            self._weak = weakref.ref(handle)
            return cerulion.ExternalSource.device_fd(handle)

        def tick(self):
            pass

    @cerulion.node(external=True)
    class RaisingShutdownDriver:
        def external_source(self):
            handle = _DeviceHandle(21)
            self._weak = weakref.ref(handle)
            return cerulion.ExternalSource.device_fd(handle)

        def tick(self):
            pass

        def shutdown(self):
            raise RuntimeError("shutdown boom")

    was_enabled = gc.isenabled()
    gc.disable()
    try:
        schemas = cerulion.SchemaSet.builtins()
        rt = _Runtime(Driver, None, schemas, None, None, {})
        assert rt.external_source() == ("device_fd", 19)
        assert rt.instance._weak() is not None
        rt.shutdown()
        assert rt.instance._weak() is None

        rt2 = _Runtime(RaisingShutdownDriver, None, schemas, None, None, {})
        assert rt2.external_source() == ("device_fd", 21)
        assert rt2.instance._weak() is not None
        with pytest.raises(RuntimeError, match="shutdown boom"):
            rt2.shutdown()
        assert rt2.instance._weak() is None
    finally:
        if was_enabled:
            gc.enable()

    # A handle also owned by user code is not forcibly closed on shutdown.
    shared = _DeviceHandle(23)

    @cerulion.node(external=True)
    class SharedOwnerDriver:
        def external_source(self):
            return cerulion.ExternalSource.device_fd(shared)

        def tick(self):
            pass

    rt3 = _Runtime(SharedOwnerDriver, None, cerulion.SchemaSet.builtins(), None, None, {})
    assert rt3.external_source() == ("device_fd", 23)
    rt3.shutdown()
    assert not shared.closed
