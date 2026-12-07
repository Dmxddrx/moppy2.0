#!/usr/bin/env python3
"""Phase 4 integration test for the persistent Moppy UART bridge.

Run only after moppy_uart_bridge.py has been uploaded to the Pi.
This test does not require or authorize energizing the drive motors.
"""

import time

from moppy_uart_bridge import (
    MoppyUARTBridge,
    MSG_ACK,
    MSG_NACK,
    STATUS_OK,
    STATUS_OUTPUT_INHIBITED,
    ERROR_NOT_ARMED,
    ERROR_OUT_OF_RANGE,
)


WAIT_FOR_TELEMETRY_S = 2.0


def report_response(name, response, expected_type, expected_status):
    actual_type = response["type"]
    actual_status = response.get("status")
    passed = actual_type == expected_type and actual_status == expected_status

    type_name = "ACK" if actual_type == MSG_ACK else "NACK"
    print(
        f"[{type_name}] {name}: sequence={response.get('sequence')} "
        f"status=0x{actual_status:02X} "
        f"{'PASS' if passed else 'FAIL'}"
    )
    return passed


def main():
    passed = 0
    total = 0
    bridge = MoppyUARTBridge()

    print("===================================")
    print(" MOPPY PHASE 4 BRIDGE TEST")
    print("===================================")
    print("Drive output must remain INHIBITED (CONTROL_MANAGER_ALLOW_DRIVE_OUTPUT=0U).")
    print("Keep the main drive supply disconnected for this test.")
    print()

    try:
        bridge.start()

        # TEST 1: Confirm request/response and establish recent-link status.
        print("TEST 1: PING / PONG")
        pong = bridge.ping(timeout_s=2.0)
        ok = pong["type"] == 0x02
        print(f"[{'PASS' if ok else 'FAIL'}] PONG sequence={pong['sequence']}")
        total += 1
        passed += int(ok)

        # TEST 2: Wait briefly for the STM32's 50 Hz telemetry stream.
        print("\nTEST 2: TELEMETRY RECEIVING")
        deadline = time.monotonic() + WAIT_FOR_TELEMETRY_S
        telemetry = bridge.get_latest_telemetry()
        while telemetry is None and time.monotonic() < deadline:
            time.sleep(0.05)
            telemetry = bridge.get_latest_telemetry()

        ok = telemetry is not None
        if ok:
            print(
                f"[PASS] timestamp={telemetry['timestamp_ms']} ms "
                f"encoders=({telemetry['encoder1']}, {telemetry['encoder2']}) "
                f"MPU valid={telemetry['mpu_valid']} "
                f"HMC valid={telemetry['hmc_valid']}"
            )
        else:
            print("[FAIL] No telemetry received before timeout")
        total += 1
        passed += int(ok)

        # TEST 3: ARM must be logically accepted but physically inhibited.
        print("\nTEST 3: ARM WITH OUTPUT INHIBITED")
        response = bridge.arm()
        ok = report_response(
            "ARM", response, MSG_ACK, STATUS_OUTPUT_INHIBITED
        )
        total += 1
        passed += int(ok)

        # TEST 4: Valid velocity request is parsed but must not energize motors.
        print("\nTEST 4: VALID VELOCITY REQUEST WHILE LOGICALLY ARMED")
        response = bridge.set_velocity(100, 0)
        ok = report_response(
            "SET_VELOCITY", response, MSG_ACK, STATUS_OUTPUT_INHIBITED
        )
        total += 1
        passed += int(ok)

        # TEST 5: STM32, not Python, rejects a value beyond configured limits.
        print("\nTEST 5: STM32 VELOCITY RANGE CHECK")
        response = bridge.set_velocity(300, 0)
        ok = report_response(
            "OUT_OF_RANGE", response, MSG_NACK, ERROR_OUT_OF_RANGE
        )
        total += 1
        passed += int(ok)

        # TEST 6: DISARM and confirm commands are rejected afterward.
        print("\nTEST 6: DISARM")
        response = bridge.disarm()
        ok = report_response("DISARM", response, MSG_ACK, STATUS_OK)
        total += 1
        passed += int(ok)

        print("\nTEST 7: MOTION REQUEST WHILE DISARMED")
        response = bridge.set_velocity(100, 0)
        ok = report_response(
            "DISARMED_VELOCITY", response, MSG_NACK, ERROR_NOT_ARMED
        )
        total += 1
        passed += int(ok)

        print("\nTEST 8: STOP")
        response = bridge.stop()
        ok = report_response("STOP", response, MSG_ACK, STATUS_OK)
        total += 1
        passed += int(ok)

    except Exception as exc:
        print(f"[ERROR] Phase 4 test aborted: {exc}")

    finally:
        # close() sends one final best-effort STOP if the link is still live.
        bridge.close(send_stop=True)

    status = bridge.get_status()
    print("\n===================================")
    print(f"PHASE 4 TESTS: {passed}/{total} passed")
    print(f"UART connected at end: {status['connected']}")
    print(f"Valid RX frames: {status['stats']['rx_frames']}")
    print(f"Telemetry frames: {status['stats']['telemetry_frames']}")
    print(f"CRC errors: {status['parser_crc_errors']}")
    print(f"Bad headers: {status['parser_bad_headers']}")
    print(f"Heartbeats transmitted: {status['stats']['heartbeats_sent']}")
    print(f"PONG responses: {status['stats']['pongs_received']}")

    if passed == total and total == 8 and status["parser_crc_errors"] == 0 and status["parser_bad_headers"] == 0:
        print("PHASE 4 BRIDGE TEST: PASS")
    else:
        print("PHASE 4 BRIDGE TEST: NOT FULLY VERIFIED")


if __name__ == "__main__":
    main()
