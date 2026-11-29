"""Wire-protocol helpers shared by the Gym environment and tests."""

from __future__ import annotations

import json
import socket
import struct
from pathlib import Path
from typing import Any, Iterable, Sequence

MAX_FRAME_BYTES = 16 * 1024 * 1024
BRANCH_SIZES = (5, 3, 3, 2, 2)
SAFE_BRANCH_DEFAULTS = (2, 1, 1, 1, 0)


class ProtocolError(RuntimeError):
    """The peer violated the AFSIMRL wire contract."""


def load_spec(path: Path) -> dict[str, Any]:
    return json.loads(path.read_text(encoding="utf-8"))


def recv_exact(conn: socket.socket, size: int) -> bytes:
    chunks: list[bytes] = []
    remaining = size
    while remaining:
        chunk = conn.recv(remaining)
        if not chunk:
            raise ProtocolError(f"connection closed with {remaining} byte(s) pending")
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


def recv_frame(conn: socket.socket) -> dict[str, Any]:
    (length,) = struct.unpack(">I", recv_exact(conn, 4))
    if length <= 0 or length > MAX_FRAME_BYTES:
        raise ProtocolError(f"invalid frame length: {length}")
    try:
        message = json.loads(recv_exact(conn, length).decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise ProtocolError(f"invalid JSON frame: {exc}") from exc
    if not isinstance(message, dict):
        raise ProtocolError("frame root must be a JSON object")
    return message


def send_frame(conn: socket.socket, message: dict[str, Any]) -> None:
    payload = json.dumps(message, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    if len(payload) > MAX_FRAME_BYTES:
        raise ProtocolError(f"frame exceeds {MAX_FRAME_BYTES} bytes")
    conn.sendall(struct.pack(">I", len(payload)) + payload)


def validate_hello(hello: dict[str, Any], spec: dict[str, Any]) -> None:
    expected = {
        "type": "HELLO",
        "protocol_version": spec["protocol_version"],
        "spec_version": spec["spec_version"],
        "obs_dim": spec["observation"]["dim"],
        "action_dim": spec["action"]["dim"],
    }
    mismatches = [
        f"{key}: expected {value!r}, got {hello.get(key)!r}"
        for key, value in expected.items()
        if hello.get(key) != value
    ]
    if mismatches:
        raise ProtocolError("HELLO mismatch: " + "; ".join(mismatches))


def encode_multidiscrete_action(action: Sequence[int] | Iterable[int]) -> list[int]:
    values = [int(value) for value in action]
    if len(values) != len(BRANCH_SIZES):
        raise ValueError(f"expected {len(BRANCH_SIZES)} action branches, got {len(values)}")

    encoded: list[int] = []
    for branch, (selected, size) in enumerate(zip(values, BRANCH_SIZES)):
        if selected < 0 or selected >= size:
            raise ValueError(f"branch {branch} action {selected} is outside [0, {size})")
        encoded.extend(1 if index == selected else 0 for index in range(size))
    return encoded


def selected_indices(one_hot: Sequence[int]) -> list[int]:
    if len(one_hot) != sum(BRANCH_SIZES):
        raise ValueError(f"expected {sum(BRANCH_SIZES)} one-hot values, got {len(one_hot)}")
    result: list[int] = []
    offset = 0
    for branch, size in enumerate(BRANCH_SIZES):
        segment = list(one_hot[offset : offset + size])
        if any(value not in (0, 1) for value in segment) or sum(segment) != 1:
            raise ValueError(f"branch {branch} is not one-hot: {segment}")
        result.append(segment.index(1))
        offset += size
    return result


def action_allowed(one_hot: Sequence[int], mask: Sequence[int]) -> bool:
    if len(one_hot) != len(mask):
        return False
    return all(not selected or bool(allowed) for selected, allowed in zip(one_hot, mask))


def project_action_to_mask(one_hot: Sequence[int], mask: Sequence[int]) -> tuple[list[int], bool]:
    """Replace a masked selection with a safe allowed item in the same branch."""
    choices = selected_indices(one_hot)
    if len(mask) != len(one_hot):
        raise ValueError(f"mask length {len(mask)} does not match action length {len(one_hot)}")

    projected: list[int] = []
    changed = False
    offset = 0
    for branch, (size, selected, default) in enumerate(zip(BRANCH_SIZES, choices, SAFE_BRANCH_DEFAULTS)):
        segment = [int(value) for value in mask[offset : offset + size]]
        allowed = [index for index, value in enumerate(segment) if value == 1]
        if not allowed:
            raise ValueError(f"mask disables every item in branch {branch}")
        chosen = selected
        if selected not in allowed:
            chosen = default if default in allowed else allowed[0]
            changed = True
        projected.extend(1 if index == chosen else 0 for index in range(size))
        offset += size
    return projected, changed
