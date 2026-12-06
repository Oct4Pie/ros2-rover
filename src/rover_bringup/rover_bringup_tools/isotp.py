"""Decode classic, normal-addressed ISO-TP messages from candump -L logs."""

import argparse
import json
import math
import re
from collections.abc import Iterable, Iterator
from dataclasses import dataclass
from pathlib import Path

TRACE_LINE = re.compile(r"^\((\d+(?:\.\d+)?)\)\s+([^\s]+)\s+([a-fA-F0-9]{3})#([a-fA-F0-9]{2,16})$")


@dataclass(frozen=True)
class Message:
    timestamp: float
    interface: str
    can_id: int
    data: bytes

    def as_uds(self) -> dict[str, str | float]:
        decoded: dict[str, str | float] = {
            "timestamp": self.timestamp,
            "interface": self.interface,
            "can_id": f"0x{self.can_id:03X}",
            "payload": self.data.hex().upper(),
        }
        if len(self.data) >= 3 and self.data[0] in (0x22, 0x62):
            decoded["kind"] = "read_data_request" if self.data[0] == 0x22 else "read_data_response"
            decoded["first_did"] = f"0x{int.from_bytes(self.data[1:3], 'big'):04X}"
        elif len(self.data) == 3 and self.data[0] == 0x7F:
            decoded["kind"] = "negative_response"
            decoded["requested_service"] = f"0x{self.data[1]:02X}"
            decoded["response_code"] = f"0x{self.data[2]:02X}"
        return decoded


@dataclass
class Transfer:
    length: int
    data: bytearray
    last_timestamp: float
    next_sequence: int = 1


def decode(lines: Iterable[str], ids: set[int], *, timeout: float = 1.0) -> Iterator[Message]:
    """Reassemble selected IDs independently per interface. Drop incomplete transfers."""
    transfers: dict[tuple[str, int], Transfer] = {}
    for line in lines:
        parsed = TRACE_LINE.fullmatch(line.strip())
        if parsed is None:
            continue
        timestamp_text, interface, arbitration, raw = parsed.groups()
        can_id = int(arbitration, 16)
        if can_id not in ids or len(raw) % 2:
            continue
        frame = bytes.fromhex(raw)
        timestamp = float(timestamp_text)
        if not math.isfinite(timestamp):
            continue
        key = (interface, can_id)
        kind, low_nibble = frame[0] >> 4, frame[0] & 0x0F
        current = transfers.get(key)
        if current and not 0 <= timestamp - current.last_timestamp <= timeout:
            del transfers[key]
            current = None

        if kind == 0:
            transfers.pop(key, None)
            if 1 <= low_nibble <= len(frame) - 1:
                yield Message(timestamp, interface, can_id, frame[1 : 1 + low_nibble])
        elif kind == 1:
            transfers.pop(key, None)
            if len(frame) == 8:
                length = (low_nibble << 8) | frame[1]
                if length > 7:
                    transfers[key] = Transfer(length, bytearray(frame[2:]), timestamp)
        elif kind == 2 and current:
            remaining = current.length - len(current.data)
            if low_nibble != current.next_sequence or len(frame) - 1 < min(remaining, 7):
                del transfers[key]
                continue
            current.data.extend(frame[1 : 1 + remaining])
            current.last_timestamp = timestamp
            current.next_sequence = (current.next_sequence + 1) % 16
            if len(current.data) == current.length:
                yield Message(timestamp, interface, can_id, bytes(current.data))
                del transfers[key]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument(
        "id", nargs="+", type=lambda value: int(value, 16), help="11-bit CAN ID in hex"
    )
    parser.add_argument("--timeout", type=float, default=1.0)
    args = parser.parse_args()
    if any(not 0 <= can_id <= 0x7FF for can_id in args.id):
        parser.error("CAN IDs must fit in 11 bits")
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout must be finite and positive")
    try:
        with args.trace.open(encoding="utf-8") as capture:
            for message in decode(capture, set(args.id), timeout=args.timeout):
                print(json.dumps(message.as_uds()))
    except OSError as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
