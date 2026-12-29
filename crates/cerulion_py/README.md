# Cerulion Python client

For a [Python release listed on PyPI](https://pypi.org/project/cerulion/), use
Python 3.10 through 3.14:

```console
pip install cerulion
```

Every wheel includes `cerulion.rcp.RcpClient`. To list the tools on a local
`cerulion-rcpd` server, set `CERULION_RCP_TOKEN` to the server's bearer token:

```python
import os
from cerulion.rcp import RcpClient

with RcpClient(
    "http://127.0.0.1:7801/mcp",
    token=os.environ["CERULION_RCP_TOKEN"],
) as robot:
    tools = robot.list_tools()
```

| Python and platform | What pip installs |
|---|---|
| Standard CPython on Linux `x86_64` or `aarch64` with glibc 2.28 or later | Native wheel with RCP, local shared-memory transport, and `numpy>=1.26` as a dependency |
| Standard CPython on macOS 11 or later on Apple silicon (`arm64`) | Native wheel with RCP, local shared-memory transport, and `numpy>=1.26` as a dependency |
| Windows, Intel macOS, free-threaded CPython, and other environments without a compatible native wheel | Pure-Python wheel with RCP and `cerulion.so101` |

The NumPy dependency marker checks the Python implementation, OS, and CPU
architecture. It can also apply to a pure-Python install, for example on Linux
with an older glibc. The RCP client itself uses only the standard library.

## Use local shared memory

On a native install, publishers and subscribers exchange frames on the same
host:

```python
import cerulion

session = cerulion.connect()
pub = session.publisher("/topic", schema_hash=1, max_payload_len=1 << 20)
sub = session.subscriber("/topic", depth=4)

pub.publish(b"hello", timestamp_ns=42)   # single-copy publish
frame = sub.receive(1000)
print(frame.to_bytes())
frame.release()
```

The frame's payload is a zero-copy view. `frame.to_bytes()` returns the payload
materialised (copies).

## Build from source

In a Python virtual environment, install maturin and build from the
[Cerulion source checkout](https://github.com/cerulion-inc/cerulion):

```console
pip install maturin
cd crates/cerulion_py
RUSTUP_TOOLCHAIN=1.95.0 maturin develop --release
```

On Python 3.10, pass `--no-default-features` to build the non-`abi3` extension:

```console
RUSTUP_TOOLCHAIN=1.95.0 maturin develop --release --no-default-features
```

On supported Unix source-build hosts outside the wheel matrix, such as Intel
macOS, install NumPy if the build did not install it:

```console
python -m pip install 'numpy>=1.26'
```

[Building Python nodes](https://github.com/cerulion-inc/cerulion/blob/main/docs/python.md#writing-nodes-in-python)
with `cerulion_pynode` requires a Cerulion source checkout.

See the [Python guide](https://github.com/cerulion-inc/cerulion/blob/main/docs/python.md)
for the client APIs and the
[RCP guide](https://github.com/cerulion-inc/cerulion/blob/main/docs/rcp.md)
for server setup.

## License

Cerulion is licensed under
[AGPL-3.0-only](https://github.com/cerulion-inc/cerulion/blob/main/LICENSE).
Cerulion Inc. offers a
[commercial license](https://github.com/cerulion-inc/cerulion/blob/main/docs/legal/COMMERCIAL.md).
