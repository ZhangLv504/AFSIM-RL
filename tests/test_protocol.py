from __future__ import annotations

import pytest

from afsim_rl.protocol import (
    ProtocolError,
    action_allowed,
    encode_multidiscrete_action,
    project_action_to_mask,
    recv_frame,
    selected_indices,
    send_frame,
    validate_hello,
)


def test_frame_round_trip() -> None:
    class MemorySocket:
        def __init__(self) -> None:
            self.buffer = bytearray()

        def sendall(self, data: bytes) -> None:
            self.buffer.extend(data)

        def recv(self, size: int) -> bytes:
            chunk = bytes(self.buffer[:size])
            del self.buffer[:size]
            return chunk

    transport = MemorySocket()
    expected = {"type": "OBS", "obs": [0.25, -0.5], "events": ["1.0|FIRE|BLUE1_x"]}
    send_frame(transport, expected)  # type: ignore[arg-type]
    assert recv_frame(transport) == expected  # type: ignore[arg-type]


def test_action_encoding_and_mask() -> None:
    encoded = encode_multidiscrete_action([2, 1, 1, 1, 0])
    assert encoded == [0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 0, 0, 1, 1, 0]
    assert selected_indices(encoded) == [2, 1, 1, 1, 0]
    assert action_allowed(encoded, [1] * 15)
    mask = [1] * 15
    mask[2] = 0
    assert not action_allowed(encoded, mask)


def test_invalid_branch_is_rejected() -> None:
    with pytest.raises(ValueError):
        encode_multidiscrete_action([5, 1, 1, 1, 0])


def test_masked_action_is_projected_to_safe_default() -> None:
    encoded = encode_multidiscrete_action([4, 1, 1, 1, 1])
    mask = [1] * 15
    mask[4] = 0
    mask[14] = 0
    projected, changed = project_action_to_mask(encoded, mask)
    assert changed
    assert selected_indices(projected) == [2, 1, 1, 1, 0]
    assert action_allowed(projected, mask)


def test_hello_mismatch_is_rejected() -> None:
    spec = {"protocol_version": 1, "spec_version": 1, "observation": {"dim": 36}, "action": {"dim": 15}}
    hello = {"type": "HELLO", "protocol_version": 1, "spec_version": 2, "obs_dim": 36, "action_dim": 15}
    with pytest.raises(ProtocolError, match="spec_version"):
        validate_hello(hello, spec)
