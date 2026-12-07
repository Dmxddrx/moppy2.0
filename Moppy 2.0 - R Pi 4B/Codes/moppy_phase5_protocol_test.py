#!/usr/bin/env python3
"""Offline protocol/parser tests for Moppy UART v1.

Run from the Raspberry Pi Codes directory. Does not open the UART port.
"""

from moppy_uart_bridge import (
    MoppyUARTBridge,
    UARTFrameParser,
    VERSION,
    SYNC,
    MSG_PING,
    MSG_COMMAND,
    build_frame,
    crc16_ccitt_false,
)


def check(condition: bool, label: str) -> None:
    if not condition:
        raise AssertionError(label)
    print(f"[PASS] {label}")


def main() -> None:
    print("===================================")
    print(" MOPPY PHASE 5A - OFFLINE PROTOCOL")
    print("===================================")

    # CRC-16/CCITT-FALSE standard check value.
    check(crc16_ccitt_false(b"123456789") == 0x29B1,
          "CRC-16/CCITT-FALSE reference vector")

    # Round-trip a basic frame.
    parser = UARTFrameParser()
    packet = build_frame(MSG_PING, 0x1234)
    frames = parser.feed(packet)
    check(len(frames) == 1 and frames[0]["type"] == MSG_PING
          and frames[0]["sequence"] == 0x1234 and frames[0]["payload"] == b"",
          "basic frame round-trip")

    # Feed a frame across arbitrary read boundaries.
    parser.reset()
    packet = build_frame(MSG_COMMAND, 0x2345, b"\x10\x64\x00\x00\x00")
    frames = []
    for chunk in (packet[:1], packet[1:4], packet[4:7], packet[7:9], packet[9:]):
        frames.extend(parser.feed(chunk))
    check(len(frames) == 1 and frames[0]["sequence"] == 0x2345,
          "split frame across multiple UART reads")

    # Feed several consecutive frames in one read.
    parser.reset()
    packet1 = build_frame(MSG_PING, 0x3001)
    packet2 = build_frame(MSG_PING, 0x3002)
    packet3 = build_frame(MSG_PING, 0x3003)
    frames = parser.feed(packet1 + packet2 + packet3)
    check([f["sequence"] for f in frames] == [0x3001, 0x3002, 0x3003],
          "multiple concatenated frames")

    # A valid payload may contain the synchronization bytes.
    parser.reset()
    payload = b"\xA5\x5A\x00\xA5\x5A"
    frames = parser.feed(build_frame(MSG_COMMAND, 0x3456, payload))
    check(len(frames) == 1 and frames[0]["payload"] == payload,
          "sync bytes inside payload do not break parsing")

    # Invalid CRC must be discarded; the following valid frame must survive.
    parser.reset()
    bad = bytearray(build_frame(MSG_PING, 0x4001))
    bad[-1] ^= 0x80
    good = build_frame(MSG_PING, 0x4002)
    frames = parser.feed(bytes(bad) + good)
    check(parser.crc_errors == 1 and [f["sequence"] for f in frames] == [0x4002],
          "CRC failure is counted and parser resynchronizes")

    # Invalid version and excessive length must not prevent later recovery.
    parser.reset()
    bad_version = SYNC + bytes((VERSION + 1, MSG_PING, 0, 0x01, 0x40, 0, 0))
    good = build_frame(MSG_PING, 0x5001)
    frames = parser.feed(bad_version + good)
    check(parser.bad_headers >= 1 and [f["sequence"] for f in frames] == [0x5001],
          "invalid protocol version is rejected and parser recovers")

    parser.reset()
    oversize = SYNC + bytes((VERSION, MSG_PING, 65, 0, 0))
    good = build_frame(MSG_PING, 0x5002)
    frames = parser.feed(oversize + good)
    check(parser.bad_headers >= 1 and [f["sequence"] for f in frames] == [0x5002],
          "oversized payload length is rejected and parser recovers")

    # The bridge sequence generator skips zero when uint16 wraps.
    bridge = MoppyUARTBridge()
    bridge._sequence = 0xFFFE
    generated = [bridge._next_sequence() for _ in range(4)]
    check(generated == [0xFFFE, 0xFFFF, 0x0001, 0x0002],
          "Pi sequence counter wraps from 0xFFFF to 0x0001")

    print("-----------------------------------")
    print("PHASE 5A OFFLINE PROTOCOL TEST: PASS")


if __name__ == "__main__":
    main()
