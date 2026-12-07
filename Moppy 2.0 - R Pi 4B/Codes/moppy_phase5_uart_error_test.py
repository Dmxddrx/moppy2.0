#!/usr/bin/env python3
"""Controlled UART framing-error recovery check.

This changes only the Pi UART baud rate briefly; STM32 remains at 115200.
Use only with the drive supply disconnected and CONTROL_MANAGER_ALLOW_DRIVE_OUTPUT=0U.
Stop moppy_uart_bridge.py first. This does not connect or switch any power rails.
"""

import time

try:
    import serial
except ImportError as exc:
    raise SystemExit("Install PySerial first: sudo apt install python3-serial") from exc

from moppy_uart_bridge import (
    DEFAULT_UART_PORT,
    DEFAULT_BAUD_RATE,
    MSG_PING,
    MSG_PONG,
    UARTFrameParser,
    build_frame,
)


def wait_for_pong(ser, parser, sequence: int, timeout_s: float) -> bool:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        chunk = ser.read(256)
        if not chunk:
            continue
        for frame in parser.feed(chunk):
            if frame["type"] == MSG_PONG and frame["sequence"] == sequence:
                return True
    return False


def main() -> None:
    print("===================================")
    print(" MOPPY PHASE 5C - UART ERROR CHECK")
    print("===================================")
    print("This test briefly transmits at 9600 baud while STM32 remains at 115200.")
    print("It may create UART framing errors; it sends no motor commands.")

    ser = serial.Serial(
        DEFAULT_UART_PORT,
        DEFAULT_BAUD_RATE,
        timeout=0.02,
        write_timeout=0.5,
        exclusive=True,
    )
    parser = UARTFrameParser()
    try:
        ser.reset_input_buffer()
        ser.reset_output_buffer()
        ser.write(build_frame(MSG_PING, 0x7300))
        ser.flush()
        if not wait_for_pong(ser, parser, 0x7300, 1.0):
            raise RuntimeError("Baseline PING/PONG failed; aborting error injection")
        print("[PASS] Baseline PING/PONG")

        # A baud mismatch generates malformed serial sampling without changing
        # the 3.3 V logic level or touching the power wiring.
        ser.baudrate = 9600
        ser.write(b"\x00" * 6)
        ser.flush()
        time.sleep(0.10)
        ser.baudrate = DEFAULT_BAUD_RATE
        time.sleep(0.10)
        print("[INFO] Baud restored to 115200")

        ser.reset_input_buffer()
        ser.write(build_frame(MSG_PING, 0x7301))
        ser.flush()
        recovered = wait_for_pong(ser, parser, 0x7301, 2.0)
        if not recovered:
            raise RuntimeError("No PONG after baud mismatch; inspect RX DMA recovery")
        print("[PASS] PING/PONG recovered after malformed UART traffic")
        print("[CHECK] In STM32 debugger inspect:")
        print("        uart_link_dbg_uart_errors       (should increase if HAL detected FE/ORE)")
        print("        uart_link_dbg_rx_restart_failures (should remain unchanged)")
        print("        uart_link_dbg_valid_frames       (should increase after recovery)")
        print("PHASE 5C LINK RECOVERY: PASS")
        print("HAL ERROR EVENT: confirm from STM32 debugger counters")

    finally:
        ser.baudrate = DEFAULT_BAUD_RATE
        ser.close()


if __name__ == "__main__":
    main()
