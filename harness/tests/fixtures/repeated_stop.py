# SPDX-License-Identifier: AGPL-3.0-only
"""Start the sim server with a trigger for two interrupts in the same shutdown window."""
import signal
import sys
import time
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from playground import app  # noqa: E402
from playground.cli import main  # noqa: E402


def interrupt_twice(_sig, _frame):
    # Give the handlers a fixed gap even if the process pauses between them. Stdio reads the clock
    # from its event loop, after this callback returns.
    now = time.monotonic()
    readings = iter((now, now + 0.1))

    def monotonic():
        value = next(readings)
        if value != now:
            app.time = time
        return value

    app.time = SimpleNamespace(monotonic=monotonic)
    # Uvicorn forces an exit only on a second SIGINT before lifespan shutdown starts.
    signal.raise_signal(signal.SIGINT)
    signal.raise_signal(signal.SIGINT)


if __name__ == "__main__":
    signal.signal(signal.SIGUSR1, interrupt_twice)
    sys.exit(main())
