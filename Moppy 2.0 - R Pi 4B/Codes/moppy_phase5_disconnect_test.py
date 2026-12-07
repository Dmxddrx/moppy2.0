#!/usr/bin/env python3
"""Abrupt Pi-process-loss / STM32 heartbeat-watchdog test.

Usage:
  python3 -u moppy_phase5_disconnect_test.py arm-hold
  # kill that process with SIGKILL after it confirms ARM (do not Ctrl+C)
  # wait at least 0.8 seconds
  python3 moppy_phase5_disconnect_test.py verify

Output remains hardware-inhibited. No motor supply is required or permitted.
"""

import argparse
import os
import time

from moppy_uart_bridge import (
    MoppyUARTBridge,
    MSG_ACK,
    MSG_NACK,
    STATUS_OUTPUT_INHIBITED,
    ERROR_NOT_ARMED,
)


def wait_connected(bridge: MoppyUARTBridge, timeout_s: float = 5.0) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if bridge.is_connected:
            return
        time.sleep(0.05)
    raise TimeoutError("No valid STM32 frames received within 5 seconds")


def arm_hold() -> None:
    bridge = MoppyUARTBridge()
    bridge.start()
    wait_connected(bridge)
    response = bridge.arm(timeout_s=2.0)
    if response["type"] != MSG_ACK or response.get("status") != STATUS_OUTPUT_INHIBITED:
        bridge.close(send_stop=True)
        raise RuntimeError(f"Expected ARM ACK status 0x01; got {response}")

    print(f"[PASS] ARM accepted but drive remains inhibited; PID={os.getpid()}", flush=True)
    print("Send SIGKILL to this PID; do not use Ctrl+C (Ctrl+C performs orderly STOP).", flush=True)
    print("Example from another shell: kill -9 <PID>", flush=True)

    # Intentionally keep heartbeats alive until the process is killed.
    while True:
        time.sleep(1.0)


def verify_watchdog() -> None:
    bridge = MoppyUARTBridge()
    bridge.start()
    try:
        wait_connected(bridge)
        # Do not ARM again. A newly running Pi sends heartbeats, but the STM32
        # must remain logically DISARMED after the previous heartbeat timeout.
        time.sleep(0.20)
        response = bridge.set_velocity(50, 0, timeout_s=2.0)
        ok = response["type"] == MSG_NACK and response.get("status") == ERROR_NOT_ARMED
        print(
            f"[{'PASS' if ok else 'FAIL'}] post-reconnect SET_VELOCITY: "
            f"type=0x{response['type']:02X} status=0x{response.get('status', 0):02X}"
        )
        if not ok:
            raise RuntimeError("STM32 did not remain DISARMED after Pi heartbeat loss")
        print("PHASE 5D PI DISCONNECT / WATCHDOG: PASS")
    finally:
        bridge.close(send_stop=True)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=("arm-hold", "verify"))
    args = ap.parse_args()

    if args.mode == "arm-hold":
        arm_hold()
    else:
        verify_watchdog()


if __name__ == "__main__":
    main()
