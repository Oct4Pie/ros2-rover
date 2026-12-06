from pathlib import Path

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
