import builtins
import os
import struct

import cerulion
from cerulion.msgs.geometry_msgs import Vector3

CASE = os.environ["CERULION_PYNODE_CASE"]
HASH = 15293913555552287199


def refused(call, error, text):
    try:
        call()
    except error as exc:
        if text not in str(exc):
            raise AssertionError(str(exc)) from exc
    else:
        raise AssertionError(f"expected {error.__name__}: {text}")


@cerulion.node(external=True, uses_live_io=True)
class External:
    out = cerulion.output(Vector3)

    def init(self, ctx: cerulion.NodeContext):
        self.queries = 0
        self.ticks = 0
        self.device = None
        if CASE == "raw_init_fail":
            topic = os.environ["CERULION_TEST_RAW_TOPIC"]
            self.publisher = ctx.raw_ingress().create_publisher(topic, Vector3)
            raise RuntimeError("init boom after raw publisher")
        if CASE != "raw":
            return
        topic = os.environ["CERULION_TEST_RAW_TOPIC"]
        escaped = getattr(builtins, "_cerulion_external_escape", None)
        if escaped is not None:
            old_ctx, factory, pub, node_ingress = escaped
            for call in (
                old_ctx.raw_ingress,
                node_ingress,
                lambda: factory.create_publisher(topic, Vector3),
                lambda: pub.publish_raw(b""),
                lambda: pub.publish({"x": 0.0, "y": 0.0, "z": 0.0}),
                pub.register_egress,
            ):
                refused(call, RuntimeError, "no longer alive")
            pub.close()
            delattr(builtins, "_cerulion_external_escape")
            return
        node_ingress = getattr(self, "raw_ingress")
        factory = node_ingress()
        self.publisher = factory.create_publisher(topic, "geometry_msgs/Vector3")
        self.publisher.register_egress()
        self.shutdown_topic = topic + "/shutdown"
        with ctx.raw_ingress().create_publisher(
            topic + "/closed", schema_hash=HASH, max_slice_len=64, full_queue="discard"
        ) as closed:
            refused(lambda: closed.publish({}), TypeError, "requires a publisher created with a schema")
        refused(closed.register_egress, RuntimeError, "publisher is closed")
        closed.close()
        setattr(builtins, "_cerulion_external_escape", (ctx, factory, self.publisher, node_ingress))

    def external_source(self):
        self.queries += 1
        assert self.queries == 1, "the host queried the Python hook more than once"
        if CASE == "negative":
            return cerulion.ExternalSource.device_fd(-1)
        if CASE == "invalid":
            return ("device_fd", 0)
        if CASE == "device":
            reader = os.fdopen(int(os.environ["CERULION_TEST_EXTERNAL_FD"]), "rb", buffering=0)
            self.device = reader.fileno()
            return cerulion.ExternalSource.device_fd(reader)
        if CASE == "doorbell":
            return cerulion.ExternalSource.doorbell_fd(int(os.environ["CERULION_TEST_EXTERNAL_FD"]))
        return cerulion.ExternalSource.host_driven()

    def tick(self):
        self.ticks += 1
        if CASE != "raw":
            value = os.read(self.device, 1)[0] if self.device is not None else self.ticks
            getattr(self, "publish")("out", {"x": value, "y": 0.0, "z": 0.0})
            return

        frame = struct.pack("<QIIIIQQddd", HASH, 64, 64, 0, 73, 101, 0, -4.0, 5.0, 6.0)
        refused(
            lambda: self.publisher.publish_raw(struct.pack("<Q", HASH + 1) + frame[8:]),
            ValueError,
            "Schema mismatch",
        )
        refused(lambda: self.publisher.publish_raw(frame[:16]), ValueError, "undersized message")
        refused(lambda: self.publisher.publish_raw(memoryview(frame)[::2]), TypeError, "contiguous")
        assert self.publisher.publish({"x": 1.0, "y": 2.0, "z": 3.0}, timestamp_ns=97, sequence=41) == 1
        assert self.publisher.publish_raw(memoryview(frame)) == 1
        assert self.publisher.publish({"x": 7.0, "y": 8.0, "z": 9.0}) == 1

    def shutdown(self):
        if CASE == "raw" and hasattr(self, "shutdown_topic"):
            self.shutdown_pub = getattr(self, "raw_ingress")().create_publisher(
                self.shutdown_topic, Vector3
            )
            assert (
                self.shutdown_pub.publish(
                    {"x": 9.0, "y": 8.0, "z": 7.0}, timestamp_ns=202, sequence=5
                )
                == 1
            )
            print("shutdown_raw_published=1", flush=True)
