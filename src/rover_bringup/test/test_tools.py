import shlex
import subprocess
from itertools import zip_longest
from pathlib import Path

from hypothesis import example, given, settings
from hypothesis import strategies as st
from rover_bringup_tools.evaluation import align, score
from rover_bringup_tools.isotp import decode


def test_replays_uds_read_and_negative_response() -> None:
    with (Path(__file__).parent / "fixtures" / "diagnostics.log").open() as trace:
        request, response, error = list(decode(trace, {0x7E0, 0x7E8}))
    assert request.as_uds()["kind"] == "read_data_request"
    assert response.as_uds()["first_did"] == "0xF190"
    assert response.data == b"\x62\xf1\x90ROVER000000000001"
    assert error.as_uds()["response_code"] == "0x31"


def test_isotp_checks_timeout_and_consecutive_sequence() -> None:
    prefix = "(1.000000) can0 7E8#100862F190524F56\n"
    for invalid in (
        "(2.001000) can0 7E8#2145520000000000",
        "(1.001000) can0 7E8#2245520000000000",
        "(1.001000) can1 7E8#2145520000000000",
        "(1.001000) can0 7E8#2145",
    ):
        assert list(decode([prefix, invalid], {0x7E8})) == []


def test_isotp_sequence_wraps_before_final_frame() -> None:
    payload = bytes(range(118))
    trace = [f"(1.000) vcan0 7E8#10{len(payload):02X}{payload[:6].hex()}"]
    for seq, start in enumerate(range(6, len(payload), 7), 1):
        trace.append(f"(1.{seq:03d}) vcan0 7E8#2{seq % 16:X}{payload[start : start + 7].hex()}")
    (message,) = decode(trace, {0x7E8})
    assert message.data == payload


def test_estimator_scoring_uses_shared_interpolated_timestamps() -> None:
    truth = [(0.0, 0.0, 0.0), (0.05, 0.05, 0.0), (0.10, 0.10, 0.0), (0.15, 0.15, 0.0)]
    custom = [(0.025, 0.025, 0.0), (0.125, 0.125, 0.0)]
    wheel = [(0.0, 0.0, 0.2), (0.10, 0.10, 0.2)]
    assert align(custom, 0.0) is None
    assert align(custom, 0.05) == (0.05, 0.0)
    assert align([truth[0], truth[-1]], 0.05) is None
    result = score(truth, {"custom": custom, "wheel": wheel})
    assert result["custom"] == {"samples": 2, "rmse_m": 0.0, "max_m": 0.0}
    assert result["wheel"] == {"samples": 2, "rmse_m": 0.2, "max_m": 0.2}


def test_isotp_ignores_an_unrepresentable_timestamp_without_losing_transfer() -> None:
    prefix = "(1.0) can0 7E8#100862F190524F56"
    suffix = "(1.01) can0 7E8#214552"
    (message,) = decode([prefix, f"({'9' * 400}) can0 7E8#214142", suffix], {0x7E8})
    assert message.timestamp == 1.01
    assert message.data == b"\x62\xf1\x90ROVER"


def isotp_frames(payload: bytes, *, pad: bool = False) -> list[bytes]:
    if len(payload) <= 7:
        frames = [bytes([len(payload)]) + payload]
    else:
        frames = [(0x1000 | len(payload)).to_bytes(2, "big") + payload[:6]]
        frames.extend(
            bytes([0x20 | (index % 16)]) + payload[offset : offset + 7]
            for index, offset in enumerate(range(6, len(payload), 7), 1)
        )
    if pad:
        frames[-1] = frames[-1].ljust(8, b"\xa5")
    return frames


@settings(derandomize=True, max_examples=80)
@given(st.binary(min_size=1, max_size=256), st.booleans())
@example(b"\x00", True)
@example(bytes(range(7)), False)
@example(bytes(range(8)), True)
@example(bytes(range(256)) * 15 + bytes(range(255)), True)
def test_isotp_reassembles_interleaved_transfers(payload: bytes, pad: bool) -> None:
    expected = {
        ("can0", 0x7E8): payload,
        ("can1", 0x7E8): b"independent interface",
        ("can0", 0x7E0): b"independent identifier",
    }
    streams = [isotp_frames(data, pad=pad) for data in expected.values()]
    trace = []
    for tick, frames in enumerate(zip_longest(*streams)):
        for (interface, can_id), frame in zip(expected, frames, strict=True):
            if frame is not None:
                trace.append(f"({tick / 100:.2f}) {interface} {can_id:03X}#{frame.hex()}")
        trace.append(f"({tick / 100:.2f}) can0 123#03aabbcc")  # Unselected identifier.
    decoded = list(decode(trace, {0x7E8, 0x7E0}))
    assert len(decoded) == len(expected)
    assert {(msg.interface, msg.can_id): msg.data for msg in decoded} == expected


def test_isotp_timeout_boundary_and_recovery_after_corruption() -> None:
    frame = "can0 7E8"
    first = f"(1) {frame}#100862F190524F56"
    complete = f"(2) {frame}#214552"
    (at_deadline,) = decode([first, complete], {0x7E8}, timeout=1.0)
    assert at_deadline.data == b"\x62\xf1\x90ROVER"

    trace = [
        first,
        f"(2.000001) {frame}#214552",  # One microsecond late.
        f"(3) {frame}#100862F190524F56",
        f"(3.1) {frame}#224552",  # Wrong counter invalidates the transfer.
        f"(3.2) {frame}#214552",  # The correct counter cannot revive it.
        f"(4) {frame}#100862F190524F56",
        f"(4.1) {frame}#214552",
        f"(4.2) {frame}#214552",  # Repeated final frame cannot publish twice.
    ]
    assert [msg.timestamp for msg in decode(trace, {0x7E8})] == [4.1]


def test_scoring_interpolates_at_limit_and_never_counts_unpaired_points() -> None:
    truth = [(0.12, 0.0, 0.0), (0.06, 0.0, 0.0), (0.0, 0.0, 0.0)]
    reference = [(0.12, 6.0, 8.0), (0.0, 0.0, 0.0)]
    assert align(sorted(reference), 0.06) == (3.0, 4.0)
    # Exact timestamp matches survive outages, while interpolation inside them does not.
    sparse = [(0.0, 3.0, 4.0), (0.121, 3.0, 4.0)]
    assert score(truth, {"ref": reference, "sparse": sparse}) == {
        "ref": {"samples": 1, "rmse_m": 0.0, "max_m": 0.0},
        "sparse": {"samples": 1, "rmse_m": 5.0, "max_m": 5.0},
    }
    assert score(truth, {"ref": reference, "missing": []}) == {}


def test_vcan_module_loader_cannot_read_checkout_artifacts() -> None:
    checkout = Path(__file__).resolve().parents[3]
    dry_run = subprocess.check_output(["make", "-n", "vcan-module"], cwd=checkout, text=True)
    commands = dry_run.replace("\\\n", " ").splitlines()
    (privileged,) = (line for line in commands if "--cap-add=SYS_MODULE" in line)
    lexer = shlex.shlex(privileged, posix=True, punctuation_chars=True)
    lexer.whitespace_split = True
    argv = list(lexer)
    assert "-v" not in argv and "--volume" not in argv
    assert argv.count("--mount") == 1
    assert (
        argv[argv.index("--mount") + 1]
        == "type=bind,source=/lib/modules,target=/lib/modules,readonly"
    )
    assert "/usr/local/bin/rover-load-vcan" in argv
