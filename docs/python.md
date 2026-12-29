# Python client (`cerulion`)

The `cerulion` package includes an RCP client for remote access to Cerulion
robots. Native wheels also provide zero-copy transport over iceoryx2 shared
memory on the local host. The Python transport does not expose cross-host
zenoh. Raw frames contain a 40-byte wire header and an opaque payload.

## Install

`cerulion` is not published to PyPI yet. Build and install from a Cerulion
source checkout (see [Build from source](#build-from-source) below), or install
a built wheel directly.

Wheel builds target Python 3.10 through 3.14 (a `cp311-abi3` wheel for Python
3.11 through 3.14 and a separate non-`abi3` `cp310` wheel for Python 3.10).
Every wheel includes `cerulion.rcp.RcpClient` and `cerulion.so101`. The local
transport requires a native wheel. The `cerulion` Python package has its own
version number (currently `0.1.0`), separate from the `cerulion` CLI and Rust
workspace version (currently `2.2.0`).

| Python and platform | What pip installs |
|---|---|
| Standard CPython on Linux `x86_64` or `aarch64` with glibc 2.28 or later | Native wheel with RCP, local shared-memory transport, and `numpy>=1.26` as a dependency |
| Standard CPython on macOS 11 or later on Apple silicon (`arm64`) | Native wheel with RCP, local shared-memory transport, and `numpy>=1.26` as a dependency |
| Windows, Intel macOS, free-threaded CPython, and other environments without a compatible native wheel | Pure-Python wheel with RCP and `cerulion.so101` |

The NumPy dependency marker checks the Python implementation, OS, and CPU
architecture. It can also apply to a pure-Python install, for example on Linux
with an older glibc. The RCP client itself uses only the standard library; on a
host where no compatible NumPy wheel exists, `pip install --no-deps cerulion`
installs the RCP client without NumPy.

### Build from source

To build the native client from a Cerulion source checkout, use a Python
virtual environment (Python 3.11 through 3.14 use the default `abi3` feature;
Python 3.10 builds a non-`abi3` extension with `--no-default-features`):

```bash
pip install maturin
cd crates/cerulion_py && RUSTUP_TOOLCHAIN=1.95.0 maturin develop --release
```

On Python 3.10:

```bash
pip install maturin
cd crates/cerulion_py && RUSTUP_TOOLCHAIN=1.95.0 maturin develop --release --no-default-features
```

On supported Unix source-build hosts outside the wheel matrix, such as Intel
macOS, install NumPy if the build did not install it:

```console
python -m pip install 'numpy>=1.26'
```

Building Python nodes with `cerulion_pynode` requires a Cerulion source
checkout and a `cerulion` CLI built from that checkout. Run this command from
the checkout root:

```bash
cargo install --path crates/cerulion_cli
```

## Writing nodes in Python

Python-authored nodes are standalone node `cdylib` libraries built against the current node ABI. The CLI creates
the embedding shim, while `node.py` contains the node logic:

```python-source
import cerulion
from cerulion.msgs.std_msgs import Int32

@cerulion.node(period_ms=10)
class Counter:
    inp = cerulion.input(Int32, depth=1)
    out = cerulion.output(Int32)

    def tick(self):
        msg = self.inp
        if msg is None:
            return
        self.out.data = msg.data
```

Create and build one with:

```shell
cerulion node create counter --lang python -i std_msgs/Int32 inp -o std_msgs/Int32 out --policy period_ms=10
cerulion node build counter
```

`node build` resolves the interpreter in this order: `$CERULION_PYTHON`,
`<workspace>/.venv/bin/python`, then `python3` on `PATH`. It first runs a
best-effort static AST determinism check on `node.py` and local sibling modules
before importing user code, refusing (`DENY`) known wall-clock calls (such as
`time.time`, `time.time_ns`, `time.monotonic`, `time.perf_counter`,
`datetime.now`, `datetime.utcnow`, `date.today`), unseeded RNG calls (such as
`random.random`, `random.randint`, `secrets.*` except `secrets.compare_digest`, `uuid.uuid1`, `uuid.uuid4`,
`os.urandom`, `numpy.random.rand`), and thread/process spawning (`threading`,
`multiprocessing`, `concurrent.futures`, `os.fork`) unless the node opts in
with `allow_non_deterministic=True`, and warning (`WARN`) on known live I/O
calls (such as `socket.socket`, `subprocess.run`, `subprocess.Popen`, `open`,
`os.listdir`, `pathlib.Path.open`, `urllib.request.urlopen`,
`http.client.HTTPConnection`) unless `uses_live_io=True` or
`allow_non_deterministic=True` is set. Because the lint is a static AST scan,
it does not catch star-imports or dynamic indirection such as `getattr`,
`__import__`, or `importlib.import_module`. It then imports
`nodes/counter/node.py`, regenerates the baked `INFO_BYTES` and `HOST_SPEC`
metadata block in `src/lib.rs`, writes the workspace's message stubs (see
[Message classes](#message-classes-cerulionmsgs)), and invokes Cargo. Set
`CERULION_SOURCE_ROOT` when running `cerulion node create --lang python` from
a checkout outside the CLI binary's parent tree. The Python process receives
`CERULION_WORKSPACE` so schema declarations resolve against the same workspace
used by the graph runtime. At run time a Python node resolves schemas against
`CERULION_WORKSPACE` when it is set, otherwise against the workspace that
contains its `nodes/<type>/` directory, so `cerulion graph run` works from any
subdirectory.

A Python node exports the same state boundary as a Rust node. Its
`cerulion.state(...)` fields (`bool`, sized ints, floats, `str`, `bytes`,
`list`, `tuple`, `dict`, `set`, `Optional`, `cerulion.Array[T, N]`,
`cerulion.NdArray[dtype, shape]`, and `reconstruct=True`), or its synchronous
`capture_state() -> bytes` and `restore_state(bytes)` hooks, are what a
Flashback anchor captures and restores; a node that declares neither holds no
state, like a Rust node that declares none, and starts from `init` on every
run. `dict` and `set` state fields keep canonical sorted iteration order across
processes regardless of `PYTHONHASHSEED`.

Its inputs follow the same discipline as a Rust node's: a periodic node reads
the latest frame of each input on every tick, and a tick with no new frame
re-reads the last one; a `trigger=True` input is served one frame per fire
(optionally with `consume="fifo"` or `consume="latest"`); a `sync_window_ms`
or `unbounded_sync=True` node reads the aligned set the scheduler chose; an
`input(..., accumulate=True, cap=N)` reads an `Accumulated` batch of every
frame received since the last fire. Inside `init(ctx)`, `tick()`, and
`shutdown()`, nodes can read typed `cerulion.param(...)` fields, call injected
clocks and host services (`self.now_ns()`, `self.virt_ns()`, `self.ext_ns()`,
`self.real_ns()`, `self.env(...)`, `self.request_shutdown()`; `virt_ns()` and
`ext_ns()` return `None` unless that clock source is active), inspect wire
metadata via `msg.wire_header()` (`WireHeader`), `msg.wire_timestamp_ns()`,
and `msg.wire_sequence()`, raise typed `cerulion.NodeError` subclasses
(`FatalNodeError`, `InvalidInputError`, `IoNodeError`, `LogicNodeError`,
`TransportNodeError`) whose error kind crosses the stable boundary, and receive
runtime events via `@cerulion.on_event(...)` (`LivelinessEvent`,
`ExpectWithinEvent`, `PromiseWithinEvent`, `BackpressureEvent`).

ROS 2 built-in messages such as `geometry_msgs/*` and `sensor_msgs/*` resolve
without a `schemas/` entry. A workspace schema with the same qualified name
overrides the built-in; the built-in messages that embed the overridden one
(`geometry_msgs/Vector3Stamped` for `geometry_msgs/Vector3`) are dropped with a
warning rather than read against a layout they no longer have. The Rust build
applies the same rule, so both languages see the same set of messages.
The built cdylib carries an rpath to the interpreter's libdir, so no
`LD_LIBRARY_PATH` is needed; rebuilding after switching interpreters refreshes it.
`node build` bakes the interpreter's site-packages (and its user site, when
that interpreter enables one) so the node imports the same `cerulion` you
installed; their `.pth` files are processed, so an editable install imports
too. `CERULION_PY_PATH` prepends paths for overrides. A `helpers.py` beside
`node.py` is private to that node type: an import of it, at module level or
inside `init`, `tick` or `shutdown`, resolves in that node's directory, and two
node types in one process each keep their own, even when other code imported a
module of the same name first. Two instances of one node type share its
modules; a rebuilt node loads them afresh.
Python node libraries use the same stable boundary as Rust nodes. Build them with Rust 1.95 or newer; their compiler need not match the CLI. Existing node libraries must be rebuilt once with `cerulion node build <node>`.

A Python node must declare exactly one scheduling policy: `period_ms`, one
`trigger=True` input, `sync_window_ms` or `unbounded_sync=True` for multiple
trigger inputs, or `external=True` for driver nodes. An `external=True` node
must define a synchronous `external_source(self) -> cerulion.ExternalSource`
hook (`ExternalSource.device_fd(...)`, `ExternalSource.doorbell_fd(...)`, or
`ExternalSource.host_driven()`) and may open dynamic ingress topics through
`ctx.raw_ingress()` (closed automatically when the node shuts down). The
`node create --lang python` command (alias `node new`) requires `-T` or
`--policy`. A `trigger=True` input is refused under `period_ms` or
`external=True`, and under `trigger=` unless it names that same input;
`trigger` must be `True` or `False`. A Python node takes `-i` and `-o`
repeatedly; a `sync_window_ms` or `unbounded_sync` node needs at least two `-i`
inputs, and each one joins the aligned set. `cerulion node modify` updates
UTF-8 Python nodes in place (ports, trigger policy, and `--no-trigger`)
atomically while preserving comments and custom code.

Inherent runtime boundaries compared to Rust nodes:
- **Single embedded CPython interpreter and GIL**: the host supports one
  interpreter per process and serializes Python execution through the GIL.
  Python-created threads and `fork()` are unsupported. The host installs no
  Python signal handlers and never changes the process's SIGINT disposition;
  graph shutdown stays with the runtime. Build one host cdylib per CPython
  minor. This path is intended for control and integration nodes, not kHz
  loops, because every tick crosses into the interpreter.
- **Rust toolchain required for `cerulion_pynode`**: building a Python node
  `cdylib` invokes Cargo with Rust 1.95 or newer to compile the embedding shim.
- **Standalone client transport scope**: `cerulion.connect()` uses local-host
  iceoryx2 shared memory; cross-host Zenoh bridging runs through `cerulion-netd`,
  QUIC operations leases live in `cerulion_remoted`, and `RcpClient` speaks MCP
  to `cerulion_rcpd`.

An output is loaned on first touch (`self.out`) and committed at the end of
the tick, or sent directly with `self.publish("out", {...})`. A variable-length
output is loaned explicitly with its lengths as element counts:
`self.loan("out", name=5, samples=3)` reserves five characters and three
doubles. A node that marks one input `trigger=True` and names no other policy
is a data-trigger node on that input:

```python
import cerulion
from cerulion.msgs.std_msgs import Int32

@cerulion.node()
class Relay:
    cmd = cerulion.input(Int32, trigger=True)
    out = cerulion.output(Int32)

    def tick(self):
        self.out.data = self.cmd.data

print(Relay.__cerulion_policy__)
```

```text
{'data_trigger': {'input_name': 'cmd'}}
```

```python
import json

@cerulion.node(period_ms=20)
class Integrator:
    gain = cerulion.param("f64", default=1.0)
    samples = cerulion.input(Int32, accumulate=True, cap=8)
    total = cerulion.state("i64", default=0)

    def tick(self):
        for sample in self.samples:
            self.total += sample.data

spec = json.loads(Integrator.__cerulion_host_spec__())
print(spec["class_name"], spec["accumulate_caps"], spec["state_fields"][0]["name"])
```

```text
Integrator [8] total
```

## Message classes (`cerulion.msgs`)

Every message is a class, one module per package: `cerulion.msgs.sensor_msgs`
holds `LaserScan`, the type a Rust node names as
`native_ros2_messages::sensor_msgs::LaserScan`. A workspace's own messages join the
same namespace from the one source file both languages read: a
`schemas/<package>/msg/<Type>.msg` file is
`from cerulion.msgs.<package> import <Type>`, a YAML schema named `pkg/Name`
is `cerulion.msgs.pkg.Name`, and a package-less YAML schema is
`cerulion.msgs.<Name>`. A package name's `-` is `_` in the module name.

The classes are built when a module is imported, from the built-ins under the
workspace `cerulion.msgs` is bound to. A node is bound to its own workspace
before its `node.py` is imported; two node types in one process each get their
own modules, the way they keep their own `helpers`. A script is bound to
`$CERULION_WORKSPACE` when it is set, else to the workspace that contains the
current directory (a `Cargo.toml` with `[workspace]` beside a `graphs/`
directory), else to the built-in messages alone.

A port, publisher, subscriber or view takes the class. Every view a schema set
opens of that schema is an instance of it, nested fields included, so
`isinstance(self.scan, LaserScan)` holds. A class names a type and cannot be
called: a value comes from a receive, a loan, or a `publish()` of a dict.
A class keeps the schema hash its set resolved it to; one used against a set
that resolves its name to a different hash (a class from another workspace, or
a set mutated since) raises `SchemaMismatch` naming both hashes.

```python
from cerulion.msgs.geometry_msgs import Vector3
from cerulion.msgs.std_msgs import Header

print(Vector3.__module__, Vector3.__cerulion_schema__)
print(hex(Vector3.__cerulion_schema_hash__))
print(issubclass(Header, cerulion.Message))
try:
    Vector3()
except TypeError as error:
    print(type(error).__name__)
```

```text
cerulion.msgs.geometry_msgs geometry_msgs/Vector3
0xd43ee5592039b9df
True
TypeError
```

A schema name in quotes still works where a class is expected:
`cerulion.input("pkg/Name")` in a node, `schema="Name", schemas=s` on a
publisher, subscriber or view. It is the escape hatch for a schema that has no
class in the bound set.

Type stubs come with the classes, so pyright and mypy check field names and
types (`self.scan.ranges` is a `float32` array). The wheel carries the stubs of
every built-in package. `cerulion node build` writes the stubs of the
workspace's set (its own packages and every built-in package) to
`<workspace>/.cerulion/python/cerulion-stubs/`, and `python -m cerulion.msgs`
writes them for a script's workspace. Point the type checker at that directory:
add `.cerulion/python` to pyright's `extraPaths`, or put the directory's
absolute path in a `.pth` file in the environment's `site-packages`, which
pyright and mypy both read.

## Connect

One process-wide transport lives behind `connect()`. Calling it again returns
the same `Session`; the session is also a no-op context manager.

```python
import cerulion

session = cerulion.connect()
print(cerulion.connect() is session)
```

```text
True
```

## Publish

`session.publisher(topic, schema_hash, max_payload_len=N)` creates a
publisher. `schema_hash` identifies the payload layout to receivers; this
client treats payloads as opaque bytes.

`publish(payload, timestamp_ns=...)` copies a contiguous buffer into one
shared-memory loan slot and stamps the wire header (schema hash, sequence,
timestamp) - a **single-copy publish**. The buffer must expose single-byte
items: `bytes`, `bytearray`, `memoryview` of bytes, or `np.uint8` arrays.
For other dtypes pass `arr.view(np.uint8)`.

`loan(n)` hands out a writable view onto a loan slot - the **zero-copy**
publish path. The slot is zero-initialised. Committing sends it; discarding
(or leaving the context manager on an exception) drops it. A live exported
view blocks `commit()` - drop the view first.

```python
pub = session.publisher("/cerulion_py/docs", schema_hash=0xC0DE, max_payload_len=1024)
pub.publish(b"hello", timestamp_ns=42)
with pub.loan(4) as loan:
    loan.payload[:] = b"data"
    loan.timestamp_ns = 7
print(pub.topic, pub.sequence)
```

```text
/cerulion_py/docs 2
```

## Subscribe

`session.subscriber(topic, depth=N)` buffers up to `depth` frames
(1 to 16; the oldest is dropped past it). `receive(timeout_ms)` blocks until a
frame arrives (releasing the GIL) and returns a `Frame` or `None` on
timeout; `try_receive()` is the non-blocking form. Iterating releases the
previous frame automatically.

```python
sub = session.subscriber("/cerulion_py/docs", depth=4)
pub.publish(b"hello", timestamp_ns=42)
frame = sub.receive(1000)
print(frame.sequence, frame.timestamp_ns, frame.to_bytes())
```

```text
2 42 b'hello'
```

```python
pub.publish(b"data", timestamp_ns=7)
frame = sub.receive(1000)
print(frame.sequence, frame.timestamp_ns, frame.to_bytes())
frame.release()
```

```text
3 7 b'data'
```

## Zero-copy contract

Received `Frame`s are views onto **shared memory - no copy happens on
receive**. `frame.raw`, `frame.payload`, and `frame.as_numpy()` are
read-only views (the segment is mapped read-only). `frame.to_bytes()`
materialises the payload - that call **copies**.

Held frames hold borrowed loan slots; the budget is
`sub.max_borrowed_samples` (currently 2). `release()` returns the slot - but
if you still hold a live view (`frame.payload`, `frame.as_numpy()`, …), the
slot stays borrowed until the view dies. Exhaust the budget and
`receive()` raises `BorrowLimitExceeded`; release frames to recover.

```python
pub.publish(b"!")
frame = sub.receive(1000)
a = frame.as_numpy()
print(a.flags.writeable, len(frame.payload))
frame.release()
del a
```

```text
False 1
```

## Waiting on several subscribers and on an event loop

`cerulion.wait_any(subscribers, timeout_ms=None)` blocks (GIL released) until
one of the subscribers has a frame and returns `(subscriber, frame)`, or
`None` once `timeout_ms` passes (`0` makes one non-blocking pass). It tries
the subscribers in the order given, so one that already has a frame wins and
no other is consumed from; a subscriber listed twice counts once. A subscriber
that has used its borrow budget does not hide a later subscriber's frame; when
no subscriber can deliver, its `BorrowLimitExceeded` is raised instead of
waiting.

`await sub.areceive(timeout_ms=None)` is `receive()` for `asyncio`: the event
loop waits on the subscriber's descriptor through `loop.add_reader`, with no
thread and no sleep loop, and the call returns a frame or `None` on timeout.
One call waits per subscriber at a time: a second raises `RuntimeError`, even
when a frame is queued. Cancelling the task, a timeout, or an error removes
the reader and frees the subscriber for the next call.

To wait with your own loop, `sub.fileno()` is the descriptor that reads as
ready while a wake notification is pending, and `sub.drain_events()` consumes
the notifications after it fires. A notification can describe a frame already
taken, so call `try_receive()` to learn whether one is queued. The descriptor
belongs to the subscriber: never read, write or close it.

```python
import asyncio

other_topic = "/cerulion_py/docs/other"
other = session.subscriber(other_topic, depth=4)
other_pub = session.publisher(other_topic, schema_hash=0xC0DE, max_payload_len=64)
other_pub.publish(b"from-other")
ready, frame = cerulion.wait_any([sub, other], timeout_ms=1000)
print(ready is other, frame.to_bytes())
frame.release()


async def main():
    pub.publish(b"async")
    frame = await sub.areceive(1000)
    print(frame.to_bytes())
    frame.release()
    print(await sub.areceive(50))


asyncio.run(main())
```

```text
True b'from-other'
b'async'
None
```

## Schemas

Typed publishers and subscribers take a message class with `schema=`: one
from `cerulion.msgs`, or one a `SchemaSet` loaded from Cerulion YAML hands out
with `schemas.message_type("Point")`.
`schemas.layout("Point")` returns the cached fixed/variable layout and
`schemas.schema_hash("Point")` returns its wire hash. Adding another schema
invalidates cached layout objects and retires each class whose schema hash
it changed: take that class from the set again.
Fixed fields are exposed as Python scalars or read-only NumPy views;
primitive variable arrays remain views into the received frame, while
`string[]` and nested-message arrays are decoded into Python lists.
`publish()` accepts a dictionary or a `Message` and encodes it field by field
into a shared-memory loan, the path `loan()` takes. A received view passed to
`publish()` is forwarded as the frame bytes it arrived as (padding included;
the header is re-stamped). Fields are also reachable by item access,
`message["copy"]`, which is the path for a field whose name is also a
`Message` method or starts with an underscore. A view opened before
`add_yaml()`, and every nested view reached through it, refuses every field
access afterwards (`SchemaError`): open it again.

```python
schemas = cerulion.SchemaSet()
schemas.add_yaml("""
schemas:
  Point:
    fields:
      float64 x: {}
      float64 y: {}
""")
Point = schemas.message_type("Point")
point_pub = session.publisher("/cerulion_py/docs/typed", schema=Point)
point_sub = session.subscriber("/cerulion_py/docs/typed", schema=Point)
point_pub.publish({"x": 1.5, "y": -2.0})
point_frame = point_sub.receive(1000)
point = point_frame.view()
print(point.copy(), isinstance(point, Point))
point_frame.release()
```

```text
{'x': 1.5, 'y': -2.0} True
```

## Typed messages

`Publisher.loan(**lengths)` reserves a writable shared-memory slot for a
typed message; the lengths are keyword-only, so the raw form `loan(64)`
raises `TypeError` on a typed publisher. `Frame.view()` maps a received
frame without copying, as the subscriber's class (`Frame.view(T)` maps it as
class `T`, `Frame.view("Name", schemas=s)` by name); its fixed arrays and primitive variable arrays are
read-only views. Use `.copy()` when a materialized, writeable owned
dictionary is needed. A dictionary passed to `publish()` is encoded
straight into a loan (a nested message given as a dictionary is encoded
to its body bytes first); a field value that does not fit its type (a
float for an integer, an out-of-range integer, a finite float that
narrows to infinity in a `float32` field, a wrong-length array) raises
`EncodeError`, also inside a fixed array of nested messages, and nothing
is sent.

Field views handed out inside a `loan()` block (NumPy arrays and raw
memoryviews over the slot) are block-scoped: if one is still alive when
the `with` block exits, commit fails, the loan is discarded unsent, and
`EncodeError` is raised - delete the view or use `.copy()` first. Both
`publish()` and writable loans accept structured values for variable nested
messages (such as `std_msgs/Header`), `string[]`, `string[N]`, `Type[]`, and
`Type[N]` in addition to pre-framed `bytes`/`bytearray`/`memoryview` buffers.
On `loan()`, passing an integer keyword reserves element counts for primitive
arrays and byte counts for other variable fields; passing a structured value
for a non-primitive variable field (such as `loan(header={...}, name=["a"])`)
reserves its exact encoded size and prefills the slot. `SchemaSet.encode_body(schema, values)`
encodes a dict or compatible `Message` into its headerless wire body bytes.
Schema constants (such as `NavSatStatus.STATUS_FIX`) are exposed as class
attributes on message classes and typed as `ClassVar` in generated `.pyi` stubs.

```python
with point_pub.loan() as point:
    point.x = 2.5
    point.y = -4.0
point_frame = point_sub.receive(1000)
point = point_frame.view()
print(point.x, point.copy())
point_frame.release()
```

```text
2.5 {'x': 2.5, 'y': -4.0}
```

## Bags

`cerulion.open_bag(path) -> Bag` opens a finalized MCAP bag written by
`cerulion bag record` or by `cerulion.create_bag` (see `docs/bag.md`); `Bag`
is a context manager.
`topics()` returns `list[TopicInfo(name, schema_name, schema_hash, count)]`
in bag channel order, excluding reserved `__cerulion/` channels
(`schema_hash` is `0` for a channel whose schema encoding is not
`cerulion`). `messages(topics=None)` returns an iterator of
`(topic, Record)` in file order; `topics` is one topic name or an iterable
of names. `Record` exposes the header attributes `schema_hash`,
`total_size`, `sequence`, and `timestamp_ns`, plus `log_time_ns` (the MCAP
`log_time` the recorder stamped), `raw`, `payload`, `to_bytes()`, and
`view(schema)`.

`messages(topics=None, start_ns=None, end_ns=None)` keeps the records whose
`log_time` lies in the half-open window `[start_ns, end_ns)`: `start_ns` is
included and `end_ns` is not, so the windows `[t0, t1)` and `[t1, t2)` never
repeat or drop a record at `t1`, and `start_ns == end_ns` selects nothing.
`start_ns > end_ns` raises `ValueError`. An omitted `end_ns` leaves the window
open, so a record at `2**64 - 1` is read. `metadata()` returns the bag's
MCAP Metadata records as `(name, {key: value})` and `attachments()` its
attachments as `(name, media_type, data)`, both in file order and read from
the data section, so a bag that omits the optional summary indexes still lists
them.

`open_bag(path, allow_unfinalized=True)` also opens a bag that a crash cut
short, over the complete messages before the cut, which are read into memory
once. `bag.completeness` reports `"finalized"`, `"truncated_at_chunk_boundary"`
(the recording stopped at a record boundary without its summary) or
`"torn_tail"` (it stopped inside a record or on a bad chunk CRC). Such a bag
has no summary: `topics()` reports each topic's first-frame schema hash with an
empty schema name, and `metadata()` and `attachments()` raise `BagError`. A bag
that cannot be read as recorded, such as a channel at a wire header version
this build does not support, raises `BagError` at open instead of opening cut
short.

Bag records are not zero-copy: the reader memory-maps the bag, and each
record is copied out of the map into owned Python bytes when the iterator
yields it. `messages()` streams the bag: the iterator keeps only its place
in the data section and the record it is yielding, so its memory does not
grow with the record count or the bag size, and a loop that stops early
never reads the rest. `topics()` takes its counts from the bag's summary
statistics, without a walk over the data. `Record.raw` owns the bytes,
`Record.payload` is a read-only memoryview over them, and records stay
valid after `bag.close()`; a `messages()` iterator, finished or not, raises
`BagError` once after its bag is closed and then stops.
`open_bag` verifies every chunk CRC in one pass before returning, so a
corrupted, truncated, or unfinalized bag raises `BagError` at open. Every
walk over the data (`open_bag`, each `messages()` iterator as it yields,
and `topics()` on a bag whose summary carries no statistics) releases the
mapped pages behind it, so resident memory stays bounded on large bags.
The one exception is a bag recorded by a release with the 32-byte wire header:
its frames are upgraded to the current 40-byte layout when the bag is first
walked, into one copy reserved at its exact size (the bag's frames plus 8 bytes
each) and held until the bag is closed. Such a bag whose copy would pass 2 GiB
raises `BagError` naming `cerulion bag migrate`, which writes a current copy of
it.
`Record.view(schema)` decodes a typed message from those bytes; `schema` is a
message class, or a schema name with `schemas=`.
A bag recorded before schema hash recipe 4 carries the earlier hash for every
type that holds a variable-size nested field or a nested array (such as
`sensor_msgs/Image`, through its `std_msgs/Header`), so `view()` with the
current class raises `SchemaMismatch` for those records. `cerulion bag migrate`
writes such a bag with the current hashes, and `view()` then accepts it.
A record whose embedded wire header is shorter than 40 bytes, or whose
`total_size` disagrees with the record length, raises `BagError`. An
unknown topic filter raises `ValueError`.

```python-source
import cerulion
from cerulion.msgs.geometry_msgs import Vector3

with cerulion.open_bag("session.mcap") as bag:
    for topic, record in bag.messages("/echo/echo/out"):
        message = record.view(Vector3)
        print(topic, record.sequence, message.x, message.y, message.z)
```

```python
try:
    cerulion.open_bag("/nonexistent/session.mcap")
except cerulion.BagError as e:
    print(type(e).__name__)
```

```text
BagError
```

`cerulion.create_bag(path, topics, chunk_max_bytes=None, compression=None)`
returns a `BagWriter` for the same format; it reads no clock, so the same calls
write the same file. Each topic is a `(topic, schema_class)` or
`(topic, schema_name, schema_hash)` tuple, a `TopicInfo`, or a dict, and
`register_topic()` adds more later. `write_message(topic, frame)` takes a
`Record`, a `Frame` or the frame's bytes. It checks the frame's length and wire
header, and the frame's `schema_hash` must equal the one its topic was
registered with, or `BagError` names both hashes. A topic that is unregistered,
or reserved (`__cerulion/`), raises `BagError` and writes nothing.
`write_metadata()` and `write_attachment()` add MCAP records, `flush()` ends the
open chunk so what was written survives a crash, `finalize()` writes the summary
and `abandon()` closes the file without one. Prefer using `BagWriter` in a
`with` block (or calling `finalize()` explicitly): as a context manager, the
writer finalizes on a normal exit (raising any finalize error) and abandons on
an exception. Dropping an open writer without `finalize()` or `abandon()` runs
a best-effort finalize and emits a `ResourceWarning` (or `RuntimeWarning` if
finalizing fails).
A writer still held by a daemon thread when the interpreter exits is never
dropped, so the bag stays unfinalized; use a `with` block or call `finalize()`
explicitly.

```python
import pathlib
import tempfile

topic = "/cerulion_py/docs"
with tempfile.TemporaryDirectory() as tmp:
    path = pathlib.Path(tmp) / "docs.mcap"
    with cerulion.create_bag(path, [(topic, "docs/Opaque", 0xC0DE)]) as writer:
        for timestamp_ns in (10, 20, 30):
            pub.publish(b"x", timestamp_ns=timestamp_ns)
            frame = sub.receive(1000)
            writer.write_message(topic, frame)
            frame.release()
    with cerulion.open_bag(path) as bag:
        print(bag.completeness)
        print([record.log_time_ns for _, record in bag.messages(start_ns=10, end_ns=30)])
        print([record.log_time_ns for _, record in bag.messages(start_ns=30)])
```

```text
finalized
[10, 20]
[30]
```

## Transforms (`cerulion.tf`)

`cerulion.tf` is deterministic SE(3) math over the same Rust crate the
runtime's frame lookups use, so the same inputs give bit-identical `float`
results on every machine. A `UnitQuaternion(x, y, z, w)` is a rotation with `w`
the scalar part, and it normalizes its input. A `Transform(translation,
rotation)` is `T_parent_child`: `apply_point` maps child coordinates to parent
coordinates, `a_b @ b_c` is `a_c`, and `a_b.inverse()` is `b_a`. Both classes
are immutable.

Construction and the operations that can overflow or leave their domain raise
`TfMathError`, with the reason in `.kind`, instead of returning NaN:
`UnitQuaternion(...)` and `UnitQuaternion.from_array` refuse a NaN or infinite
component and a quaternion shorter than 1e-12, `Transform(...)` refuses a
non-finite translation, `Transform.compose` and `Transform.inverse` refuse a
result whose translation overflows, and `UnitQuaternion.slerp` and
`Transform.interpolate` refuse a fraction that is NaN or outside `[0, 1]`.
`apply_point`, `apply_vector` and `UnitQuaternion.rotate` do not check their
input: a NaN or infinite coordinate gives a NaN or infinite result. `repr` is a
display form: the constructor normalizes, so it does not promise to rebuild the
same bits.

```python
import math

from cerulion.tf import TfMathError, Transform, UnitQuaternion

half = math.sqrt(0.5)
quarter_turn = UnitQuaternion(0.0, 0.0, half, half)
parent_child = Transform((1.0, 0.0, 0.0), quarter_turn)
x, y, z = parent_child.apply_point((1.0, 0.0, 0.0))
print(f"{x:.6f} {y:.6f} {z:.6f}")
try:
    UnitQuaternion(0.0, 0.0, 0.0, 0.0)
except TfMathError as e:
    print(e.kind)
```

```text
1.000000 1.000000 0.000000
DegenerateQuaternion
```

## Replay-testing a policy

[`examples/policy_replay/`](../crates/cerulion_py/examples/policy_replay/)
holds a helper and a pytest template that replay a recorded bag through a
policy and assert its actions against the recorded ones. Copy both files next
to your tests. `recorded_steps(bag, observation_topics, action_topic, *,
observation_delay_ns=None)` pairs each record on the action topic with one
record from every observation topic. When `observation_delay_ns` is set, each
action is paired with the newest observation on each topic whose `log_time_ns`
is at or before `action.log_time_ns - observation_delay_ns`. A fixed delay is
approximate when inference time varies. When `observation_delay_ns` is not set,
`recorded_steps` pairs each action with the newest record on every observation
topic logged before it in log order, emits one warning, and marks the result
with `pairing="assumed"`. That is the observation the policy acted on when the
robot logs a new observation only after publishing the action for the previous
one, and the recorder logged frames in the order the policy received them. A
frame logged while the policy was still computing pairs a newer observation
with that action, and the replayed action can then differ from the recorded one
(for a policy that keeps state, so can the steps after it). Action records
logged before every observation topic has an eligible record are counted in
`skipped`, not replayed. The pairing follows `log_time_ns`, not the order of
records in the file, so it stays correct when log times go back or jump, for
example after a clock reset. To keep memory bounded, delay mode releases
observations that later records superseded. An action with an earlier cutoff
can still need one of them. A bag or a sequence of records is then scanned
once more up to that action, and only the observation that pairs the action
is kept. If a later action again needs a released observation, the records
before it are read again and rebuilt into memory. The rebuilt history is kept
whole while later cutoffs stay at or below the cutoff of the action that
needed the rebuild, as when actions keep going back. Once a later cutoff
passes it, observations stay in memory only within a look-back: from the
highest cutoff seen so far back to the cutoff of the action that needed the
rebuild. The highest cutoff is counted only within the current stretch of
the timeline: when a cutoff goes back, as after a clock reset or a record
dated far in the future, the count starts again from that cutoff. The
look-back never shrinks, and it at least doubles whenever an
action needs an observation older than it, which reads the records again. So
the records are read again at most once, plus once per doubling of the
look-back, however the backdated actions are spread out. Memory is bounded by
the delay window until the second action that needs a released observation.
After that it is bounded by the observations from the cutoff of the
rebuilding action on while later cutoffs stay at or below it, and otherwise
by the observations within the look-back. When backdated actions reach
further back, the look-back, and with it the memory kept, grows to cover
them.
`RecordedSteps` over a one-shot iterator cannot read records again, so such an
action raises `ValueError`. It raises when a released observation could
pair the action; an action that no observation can pair is skipped. `assert_replay_matches(steps, policy,
recorded_action, *, atol=0.0, rtol=0.0, max_report=5, min_steps=1)` calls
`policy(step)` on every step in order and compares the result with
`recorded_action(step.action)`. With both tolerances zero the arrays must
match in dtype, shape and bytes. Otherwise each element must equal the
recorded one or satisfy `abs(replayed - recorded) <= atol + rtol *
abs(recorded)`; under a tolerance, a NaN in either array is a mismatch and an
infinity matches only an equal infinity. A failure counts every mismatching
step, notes that wrong observation pairing is a possible cause, and names the
first `max_report` by index, sequence and timestamp; the check keeps only those
report lines, not the steps, so a long failing replay does not hold its earlier
camera frames. A replay of fewer than `min_steps` steps also fails. A policy
that keeps state between calls (an action chunk queue, temporal ensembling)
reproduces the recording only from the same starting state: start the recorder
before the policy acts, reset the policy once, and replay every step in order.

```python-source
from policy_replay import assert_replay_matches, recorded_steps

with cerulion.open_bag("session.mcap") as bag:
    steps = recorded_steps(
        bag,
        ["/camera/top/image", "/arm/joint_states"],
        "/arm/command",
        observation_delay_ns=30_000_000,
    )
    result = assert_replay_matches(steps, policy, recorded_action)
```

`test_policy_replay.py` loads a LeRobot checkpoint with its saved pre- and
postprocessors and runs the check when `REPLAY_BAG` and `REPLAY_POLICY` are
set. Byte-exact replay holds on CPU with deterministic algorithms on, when the
replay runs the same weights, library versions, CPU model and `torch` thread
count as the recording: set `REPLAY_THREADS` to the `torch.get_num_threads()`
the recording ran with (default 1), and leave `REPLAY_ATOL` and `REPLAY_RTOL`
unset. A GPU replay, or a recording made on another device type, matches
within a tolerance (`REPLAY_ATOL`, `REPLAY_RTOL`). A policy that samples noise
when it acts repeats its actions only if the recording seeded the same
generator the same way (the template seeds 0 before loading the checkpoint).

## Remote control over RCP (`cerulion.rcp`)

`cerulion.rcp.RcpClient` (also re-exported at top level as `cerulion.RcpClient`)
is a pure-Python MCP Streamable HTTP client for `cerulion-rcpd` and hosted RCP
gateways. It uses only the Python 3.10+ standard library (`http.client`,
`urllib.parse`, `json`), requires no third-party HTTP packages, and works
whether or not the compiled `cerulion._native` extension is present.

To list the tools on a local server, set `CERULION_RCP_TOKEN` to the server's
bearer token:

```python-source
import os
from cerulion.rcp import RcpClient

with RcpClient(
    "http://127.0.0.1:7801/mcp",
    token=os.environ["CERULION_RCP_TOKEN"],
) as robot:
    tools = robot.list_tools()
```

Use the client as a context manager or call `connect()` and `close()` explicitly.
When the server requires a control lease, pass the lease ID and fencing token:

```python-source
from cerulion.rcp import RcpClient, RcpEstopError, RcpLeaseLockedError

with RcpClient(
    "http://127.0.0.1:7801/mcp",
    token="your-bearer-token",
    lease_id="lease-123",
    fencing_token=42,
) as rcp:
    graph = rcp.read_graph()
    arm = rcp.read_state("arm")
    tools = rcp.list_tools()
    result = rcp.call_tool("arm.step", {"q": [0.0, 0.1]})
    rcp.estop(reason="operator requested halt")
    rcp.clear_estop(reason="area clear")
```

- `RcpClient(base_url, token=None, lease_id=None, fencing_token=None, protocol_version="2025-06-18", timeout=30.0, *, allow_insecure_http=False, ssl_context=None)`
  connects to `base_url` (an empty path or `/` defaults to `/mcp`; explicit paths
  such as `/v1/robots/<id>/mcp` are preserved). Sending a bearer token or lease
  credentials over plain `http://` to a non-loopback host raises `ValueError`
  unless `allow_insecure_http=True` is passed explicitly for a trusted private
  LAN. Pass `ssl_context` to supply a custom TLS context for HTTPS.
- `connect()` sends `initialize` and `notifications/initialized`, records
  `Mcp-Session-Id` when returned by the server, and handles both
  `application/json` and `text/event-stream` SSE responses. If a request with a
  session id receives HTTP `404`, the client clears its session state before
  raising `RcpTransportError` so the next call re-initializes cleanly. The
  exception is `estop`: the client opens a new session and resends it once, and
  an error from that second attempt is raised. No other call is resent, and
  other `estop` failures (timeouts, connection errors, other HTTP statuses) are
  raised without a resend. Threads can share one client: a `404` clears only
  the session its request was sent on, never one another thread has opened
  since, and `estop` does not wait for other calls. `close()`
  sends `HTTP DELETE` with `Mcp-Session-Id` to terminate the session.
- `set_lease(lease_id, fencing_token)` and `clear_lease()` update or remove the
  `x-cerulion-lease-id` and `x-cerulion-fencing-token` request headers.
  `estop`, and a session opened to send it, never carry these headers, so a
  stale or invalid lease cannot block a stop.
- `read_graph()` reads `robot://graph` as a JSON object, `read_state(name)`
  reads `robot://state/<name>` (parsing JSON when valid and returning the raw
  text string otherwise, such as plain-text `std_msgs/String` values),
  `read_resource(uri)` reads any advertised text resource URI,
  `list_resources()` lists advertised resources across pagination cursors,
  `ping()` sends the MCP `ping` request, `list_tools()` lists advertised tools
  across pagination cursors, `call_tool(name, args=None)` invokes a tool,
  `estop(reason=None)` engages the e-stop latch, and `clear_estop(**kwargs)`
  calls `estop_clear`.
- `subscribe_resource(uri)` / `unsubscribe_resource(uri)` (and the
  `subscribe_graph()` / `unsubscribe_graph()` helpers for `robot://graph`)
  manage MCP resource subscriptions. `listen_notifications(timeout=None,
  max_events=None)` streams `RcpNotification` dicts from the session's
  standalone GET SSE channel, tracking `Last-Event-ID` across calls in the same
  session and replying to server `ping` requests automatically. When `estop`
  replaces an expired session that had subscriptions, `estop` itself succeeds or
  fails as usual, and iterating the next `listen_notifications()` raises
  `RcpTransportError` once, naming the lost URIs. Subscribe to them again, then
  listen. Subscribing to every lost URI first, or calling `close()`, clears the
  report.

RCP errors derive from `cerulion.rcp.RcpError` (also exported on `cerulion`):

- `RcpAuthError` - HTTP `401` or `403` authentication or authorization failure.
- `RcpLeaseLockedError` - HTTP `423` control-lease conflict, exposing
  `holder_email`, `holder_client`, `acquired_at`, and `observe_url`.
- `RcpRefusalError` - server tool refusal or JSON-RPC error, exposing `code`,
  `receipt`, `safety_class`, and `may_have_executed`.
- `RcpEstopError` - subclass of `RcpRefusalError` raised when the e-stop latch
  blocks a call or blocks clearing.
- `RcpTransportError` - HTTP status, socket, timeout, SSE framing, or JSON
  protocol error.

## SO-101 arm bridge (`cerulion.so101`)

`cerulion.so101` (re-exported at top level on `cerulion`) is a pure-Python
3.10+ standard-library bridge for 6-DOF SO-101 robotic arms using Feetech
STS3215 servos (servo IDs 1..6: `shoulder_pan`, `shoulder_lift`, `elbow_flex`,
`wrist_flex`, `wrist_roll`, `gripper`). Importing `cerulion.so101` works with
or without the compiled `cerulion._native` extension. Real serial hardware via
`FeetechSerialBus` imports `pyserial` lazily on `connect()` (`pip install
pyserial`).

```python-source
from cerulion.so101 import (
    FeetechSerialBus,
    NativeTopicAdapter,
    So101Bridge,
    default_so101_calibrations,
)

bus = FeetechSerialBus("/dev/ttyACM0")
topics = NativeTopicAdapter(use_typed_schema=True)
with So101Bridge(
    bus,
    topics,
    calibrations=default_so101_calibrations(),
    limit_mode="clamp",
    command_timeout_s=0.5,
) as bridge:
    bridge.start_background()
```

- **Calibration**: `JointCalibration(servo_id, name, zero_tick, direction,
  min_rad, max_rad, max_step_rad)` maps 12-bit STS3215 ticks (`0..4095`) to
  radians. `default_so101_calibrations()` returns standard 6-DOF limits and
  per-step slew bounds.
- **Verified torque-off**: torque starts OFF and is never held while idle.
  `disable_torque_verified()` disables every servo with per-servo fault
  isolation (one silent servo never blocks disabling the others), reads back
  each servo's torque register, retries unresolved IDs, and raises
  `So101TorqueOffError` if any servo refuses to release. It runs automatically
  on `stop()`, `estop()`, context-manager exit, and watchdog expiry.
- **Watchdog and e-stop**: `step()` (and `start_background()`, which calls
  `step()` at `rate_hz`) enforces `command_timeout_s` against the last accepted
  command, including when invalid commands are rejected. Standalone
  `apply_command()` calls do not run the idle timeout until `step()` is called.
  `estop()` latches under a shared lock, immediately runs verified torque-off,
  and blocks goal writes until `clear_estop()` is called.
- **Thread affinity and teleop**: native `Publisher`/`Subscriber` handles are
  thread-bound, so `NativeTopicAdapter` binds lazily on first use; pass an
  unbound adapter to `start_background()`. `So101TeleopBridge` keeps leader
  torque strictly OFF, publishes teleop commands for Flashback/MCAP recording,
  and stops the follower first on `estop()` or `stop()`.

## Errors

Client errors derive from `cerulion.CerulionError`:

- `TransportError` - transport failures (bad topic, depth outside the
  ceiling, connect-time errors, receive errors).
- `SchemaMismatch` - schema hash disagreement: a message class used against a
  set that resolves its name to a different hash, a typed publisher whose set
  changed its schema, a node input frame of another schema. Raw frames are not
  type-checked.
- `BorrowLimitExceeded` - received frames held past the borrow budget;
  `release()` frames to recover.
- `ReleasedFrame` - use of a released frame.
- `EncodeError` - facade-side checks on what is about to be sent: a payload
  larger than `max_payload_len`, committing a loan while a live buffer view
  exists, a typed `publish()` payload that is not a dict or `Message` or
  has missing, extra or ill-typed fields, and a frame handed to a typed
  publisher's `publish_frame()` that is not well-formed for its schema. A
  core `LoanCapacity` failure (loan-pool exhaustion) maps to
  `TransportError`, not `EncodeError`.
- `DecodeError` - malformed wire layout or invalid UTF-8 in a fixed or
  variable string field of a received frame.
- `SchemaError` - invalid schema documents, unknown schemas, or incompatible
  fixed layouts.
- `BagError` - bag open, read or write failures: missing files, non-MCAP
  files, truncated or unfinalized bags, unsupported wire header versions,
  malformed records, and a written frame whose topic is unregistered or
  reserved or whose `schema_hash` is not the topic's.
- `TfMathError` - a `cerulion.tf` input the math cannot honour; the reason is
  in `.kind`.

Invalid arguments raise built-in exceptions instead: `TypeError` for a
wrong argument type or a non-contiguous or non-byte buffer, `ValueError`
for using a loan after `commit()` or `discard()`, and `OverflowError` for
an integer outside its range (a negative `timeout_ms`, say).

```python
try:
    session.subscriber("/cerulion_py/docs/err", depth=0)
except cerulion.TransportError as e:
    print(type(e).__name__)
```

```text
TransportError
```
