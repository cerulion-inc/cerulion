# SPDX-License-Identifier: AGPL-3.0-only
"""Reference fixture for one positive qualification case on a trusted simulator."""

import os
import re
import secrets

from cerulion_fleet import record


def qualify(identify, inspect):
    """Use the same open session for both callbacks. Never reconnect or reroute."""
    expected = {k: os.environ["FLEET_" + k.upper()] for k in ("unit", "model", "firmware")}
    challenge = secrets.token_hex(16)
    reply = identify(challenge)
    if not isinstance(reply, dict) or reply.get("challenge") != challenge:
        raise ValueError("No fresh identity response from the simulator")

    observed = {k: reply.get(k) for k in expected}
    for key, value in observed.items():
        if not isinstance(value, str) or not re.fullmatch(r"[A-Za-z0-9_.-]{1,128}", value):
            raise ValueError(f"Missing or invalid simulator {key}")

    if observed != expected:
        record(**observed, status="fail", commands=0)
        return

    status, commands = inspect()
    if status not in ("pass", "fail") or type(commands) is not int or commands < 0:
        raise ValueError("Expected an inspection verdict and a command count")
    record(**observed, status=status, commands=commands)
