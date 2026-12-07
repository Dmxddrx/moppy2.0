#!/usr/bin/env python3
"""Live STM32 RX fault-injection tests for Moppy UART v1.

Stop moppy_uart_bridge.py before running: this script exclusively owns
/dev/ttyS0. No motor commands are sent. It sends PING frames only.
"""

import argparse
import time

try:
    import serial
except ImportError as exc:
    raise SystemExit("Install PySerial first: sudo apt install python3-serial") from exc

from moppy_uart_bridge import (
    UARTFrameParser,
    DEFAULT_UART_PORT,
    DEFAULT_BAUD_RATE,
    MSG_PING,
    MSG_PONG,
    build_frame,
)


class UARTProbe:
    def __init__(self, port: str, baudrate: int) -> None:
        self.ser = serial.Serial(
            port=port,
            baudrate=baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.02,
            write_timeout=0.5,
            exclusive=True,
        )
        self.parser = UARTFrameParser()
        self.frames = []
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()

    def close(self) -> None:
        self.ser.close()

    def send(self, packet: bytes) -> None:
        written = self.ser.write(packet)
        self.ser.flush()
        if written != len(packet):
            raise OSError(f"Short UART write: {written}/{len(packet)} bytes")

    def _read_once(self) -> None:
        chunk = self.ser.read(256)
        if chunk:
            self.frames.extend(self.parser.feed(chunk))

    def wait_for_pong(self, sequence: int, timeout_s: float) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            for index, frame in enumerate(self.frames):
                if frame["type"] == MSG_PONG and frame["sequence"] == sequence:
                    del self.frames[index]
                    return True
            self._read_once()
        return False

    def pong_seen(self, sequence: int, window_s: float) -> bool:
        deadline = time.monotonic() + window_s
        while time.monotonic() < deadline:
            for frame in self.frames:
                if frame["type"] == MSG_PONG and frame["sequence"] == sequence:
                    return True
            self._read_once()
        return any(
            frame["type"] == MSG_PONG and frame["sequence"] == sequence
            for frame in self.frames
        )


def report(ok: bool, message: str) -> None:
    print(f"[{'PASS' if ok else 'FAIL'}] {message}")
    if not ok:
        raise RuntimeError(message)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=DEFAULT_UART_PORT)
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD_RATE)
    args = ap.parse_args()

    print("===================================")
    print(" MOPPY PHASE 5B - LIVE UART FAULTS")
    print("===================================")
    print("Bridge must be stopped. Only PING frames are transmitted.")
    print("Keep drive supply disconnected and output lock at 0U.")

    probe = UARTProbe(args.port, args.baud)
    try:
        # Baseline: confirm the link before fault injection.
        probe.send(build_frame(MSG_PING, 0x7000))
        report(probe.wait_for_pong(0x7000, 1.0), "baseline PING/PONG")

        # Corrupt the CRC. The STM32 should discard it without replying.
        invalid = bytearray(build_frame(MSG_PING, 0x7100))
        invalid[-1] ^= 0x01
        probe.send(bytes(invalid))
        report(not probe.pong_seen(0x7100, 0.30),
               "invalid CRC frame receives no PONG")
        probe.send(build_frame(MSG_PING, 0x7101))
        report(probe.wait_for_pong(0x7101, 1.0),
               "valid frame succeeds immediately after bad CRC")

        # STM32 echoes sequence numbers; it does not require consecutive IDs.
        sequence_test = (0xFFFE, 0xFFFF, 0x0001, 0x002A, 0x6000, 0x6002)
        sequence_ok = True
        for sequence in sequence_test:
            probe.send(build_frame(MSG_PING, sequence))
            if not probe.wait_for_pong(sequence, 1.0):
                sequence_ok = False
                break
        report(sequence_ok,
               "non-consecutive sequence values and uint16 wrap are echoed correctly")

        # Deliberately cut a PING after its five-byte sync/header prefix.
        # The current STM32 parser has no inter-byte timeout, so the next
        # frame is expected to be consumed while completing the partial one.
        partial_sequence = 0x6200
        affected_sequence = 0x6201
        recovered_sequence = 0x6202
        partial = build_frame(MSG_PING, partial_sequence)[:5]
        probe.send(partial)
        time.sleep(0.05)  # Allow the STM32 DMA parser to consume the prefix.
        probe.send(build_frame(MSG_PING, affected_sequence))
        report(not probe.pong_seen(affected_sequence, 0.30),
               "truncated frame is discarded (following frame is sacrificed as expected)")
        probe.send(build_frame(MSG_PING, recovered_sequence))
        report(probe.wait_for_pong(recovered_sequence, 1.0),
               "parser recovers and accepts the next complete frame")

        print("-----------------------------------")
        print(f"Host parser CRC errors observed: {probe.parser.crc_errors}")
        print(f"Host parser valid frames observed: {probe.parser.valid_frames}")
        print("PHASE 5B LIVE UART FAULT TEST: PASS")

    finally:
        probe.close()


if __name__ == "__main__":
    main()
