
#!/usr/bin/env python3

import serial
import struct
import time
from collections import deque


# ============================================================
# CONFIGURATION
# ============================================================

UART_PORT = "/dev/ttyS0"
BAUD_RATE = 115200

READ_TIMEOUT = 0.05

SYNC = b"\xA5\x5A"
VERSION = 0x01

# Message types
MSG_PING = 0x01
MSG_PONG = 0x02
MSG_TELEMETRY = 0x10
MSG_COMMAND = 0x20
MSG_ACK = 0x21
MSG_NACK = 0x22
MSG_HEARTBEAT = 0x30

# Command opcodes
CMD_ARM = 0x01
CMD_DISARM = 0x02
CMD_STOP = 0x03
CMD_SET_VELOCITY = 0x10

# Result codes
STATUS_OK = 0x00
STATUS_OUTPUT_INHIBITED = 0x01

ERROR_BAD_LENGTH = 0x80
ERROR_UNKNOWN_OPCODE = 0x81
ERROR_NOT_ARMED = 0x82
ERROR_HEARTBEAT_REQUIRED = 0x83
ERROR_OUT_OF_RANGE = 0x84

MAX_PAYLOAD = 64


# ============================================================
# CRC16 — CRC-16/CCITT-FALSE
# ============================================================

def crc16_ccitt_false(data):

    crc = 0xFFFF

    for byte in data:

        crc ^= byte << 8

        for _ in range(8):

            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF

    return crc


# ============================================================
# BUILD PROTOCOL FRAME
# ============================================================

def build_frame(message_type, sequence, payload=b""):

    if len(payload) > MAX_PAYLOAD:
        raise ValueError("Payload exceeds protocol limit")

    body = (
        bytes([VERSION, message_type, len(payload)])
        + struct.pack("<H", sequence)
        + payload
    )

    crc = crc16_ccitt_false(body)

    return SYNC + body + struct.pack("<H", crc)


# ============================================================
# UART STREAM PARSER
# ============================================================

class UARTFrameParser:

    def __init__(self):

        self.buffer = bytearray()
        self.pending = deque()

        self.crc_errors = 0
        self.bad_headers = 0
        self.valid_frames = 0


    def feed(self, data):

        self.buffer.extend(data)

        while True:

            sync_position = self.buffer.find(SYNC)

            if sync_position < 0:

                if self.buffer[-1:] == SYNC[:1]:
                    self.buffer[:] = self.buffer[-1:]
                else:
                    self.buffer.clear()

                break


            if sync_position > 0:
                del self.buffer[:sync_position]


            if len(self.buffer) < 7:
                break


            version = self.buffer[2]
            payload_length = self.buffer[4]


            if version != VERSION or payload_length > MAX_PAYLOAD:

                self.bad_headers += 1

                del self.buffer[0]

                continue


            frame_length = 9 + payload_length

            if len(self.buffer) < frame_length:
                break


            packet = bytes(self.buffer[:frame_length])


            received_crc = struct.unpack(
                "<H",
                packet[-2:]
            )[0]

            calculated_crc = crc16_ccitt_false(
                packet[2:-2]
            )


            if received_crc != calculated_crc:

                self.crc_errors += 1

                del self.buffer[0]

                continue


            message_type = packet[3]

            sequence = struct.unpack(
                "<H",
                packet[5:7]
            )[0]

            payload = packet[7:-2]


            self.pending.append({
                "type": message_type,
                "sequence": sequence,
                "payload": payload
            })


            del self.buffer[:frame_length]

            self.valid_frames += 1


    def receive(self, ser):

        chunk = ser.read(256)

        if chunk:
            self.feed(chunk)


    def wait_response(
        self,
        ser,
        sequence,
        opcode,
        timeout=2.0
    ):

        deadline = time.monotonic() + timeout

        while time.monotonic() < deadline:

            while self.pending:

                frame = self.pending.popleft()

                if frame["type"] not in (MSG_ACK, MSG_NACK):
                    continue

                if frame["sequence"] != sequence:
                    continue

                if len(frame["payload"]) != 2:
                    continue

                if frame["payload"][0] != opcode:
                    continue

                return frame


            self.receive(ser)

        return None


    def drain_for(self, ser, duration):

        deadline = time.monotonic() + duration

        while time.monotonic() < deadline:
            self.receive(ser)

        # Unsolicited telemetry is deliberately discarded
        # during this test interval.
        self.pending.clear()


# ============================================================
# TEST SEQUENCE COUNTER
# ============================================================

sequence_counter = 1


def next_sequence():

    global sequence_counter

    sequence = sequence_counter

    sequence_counter = (sequence_counter + 1) & 0xFFFF

    if sequence_counter == 0:
        sequence_counter = 1

    return sequence


# ============================================================
# SEND HELPERS
# ============================================================

def send_message(ser, message_type, payload=b""):

    sequence = next_sequence()

    packet = build_frame(
        message_type,
        sequence,
        payload
    )

    ser.write(packet)
    ser.flush()

    return sequence


def send_heartbeat(ser):

    sequence = send_message(
        ser,
        MSG_HEARTBEAT
    )

    print(f"[HEARTBEAT] Sent sequence={sequence}")


def send_command(ser, opcode, extra_payload=b""):

    sequence = send_message(
        ser,
        MSG_COMMAND,
        bytes([opcode]) + extra_payload
    )

    print(
        f"[COMMAND] Sent opcode=0x{opcode:02X} "
        f"sequence={sequence}"
    )

    return sequence


# ============================================================
# CHECK COMMAND RESPONSE
# ============================================================

def check_response(
    parser,
    ser,
    sequence,
    opcode,
    expected_type,
    expected_status,
    test_name
):

    response = parser.wait_response(
        ser,
        sequence,
        opcode
    )

    if response is None:

        print(f"[FAIL] {test_name}: response timeout")
        return False


    actual_type = response["type"]
    actual_status = response["payload"][1]

    type_name = (
        "ACK" if actual_type == MSG_ACK else "NACK"
    )

    print(
        f"[{type_name}] sequence={sequence} "
        f"status=0x{actual_status:02X}"
    )


    passed = (
        actual_type == expected_type
        and actual_status == expected_status
    )


    if passed:
        print(f"[PASS] {test_name}")
    else:
        print(
            f"[FAIL] {test_name}: "
            f"expected type=0x{expected_type:02X}, "
            f"status=0x{expected_status:02X}"
        )

    return passed


# ============================================================
# MAIN
# ============================================================

def main():

    print("===================================")
    print(" MOPPY COMMAND & SAFETY TEST")
    print("===================================")

    tests_passed = 0
    tests_total = 0

    parser = UARTFrameParser()

    try:

        with serial.Serial(
            port=UART_PORT,
            baudrate=BAUD_RATE,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=READ_TIMEOUT,
            write_timeout=2.0
        ) as ser:

            time.sleep(0.2)

            ser.reset_input_buffer()

            print(f"UART: {UART_PORT}")
            print(f"Baud: {BAUD_RATE}")
            print("Protocol: Moppy UART v1")
            print("Drive output: expected INHIBITED")
            print()


            # ----------------------------------------
            # TEST 1 — HEARTBEAT BEFORE ARM
            # ----------------------------------------

            print("TEST 1: ARM WITH VALID HEARTBEAT")

            send_heartbeat(ser)

            arm_sequence = send_command(
                ser,
                CMD_ARM
            )

            tests_total += 1

            if check_response(
                parser,
                ser,
                arm_sequence,
                CMD_ARM,
                MSG_ACK,
                STATUS_OUTPUT_INHIBITED,
                "ARM accepted, drive output inhibited"
            ):
                tests_passed += 1

            print()


            # ----------------------------------------
            # TEST 2 — HEARTBEAT REFRESH
            # ----------------------------------------

            print("TEST 2: HEARTBEAT REFRESH")

            for _ in range(3):

                send_heartbeat(ser)

                parser.drain_for(
                    ser,
                    0.12
                )

            print("[PASS] Heartbeat refresh packets transmitted")
            print()


            # ----------------------------------------
            # TEST 3 — VALID VELOCITY REQUEST
            # ----------------------------------------

            print("TEST 3: SET VELOCITY WHILE ARMED")

            velocity_payload = struct.pack(
                "<hh",
                100,    # 100 mm/s linear
                0       # 0.00 deg/s angular
            )

            velocity_sequence = send_command(
                ser,
                CMD_SET_VELOCITY,
                velocity_payload
            )

            tests_total += 1

            if check_response(
                parser,
                ser,
                velocity_sequence,
                CMD_SET_VELOCITY,
                MSG_ACK,
                STATUS_OUTPUT_INHIBITED,
                "Velocity accepted without enabling motors"
            ):
                tests_passed += 1

            print()


            # ----------------------------------------
            # TEST 4 — RANGE VALIDATION
            # ----------------------------------------

            print("TEST 4: VELOCITY RANGE VALIDATION")

            excessive_velocity = struct.pack(
                "<hh",
                300,    # Exceeds ±150 mm/s
                0
            )

            range_sequence = send_command(
                ser,
                CMD_SET_VELOCITY,
                excessive_velocity
            )

            tests_total += 1

            if check_response(
                parser,
                ser,
                range_sequence,
                CMD_SET_VELOCITY,
                MSG_NACK,
                ERROR_OUT_OF_RANGE,
                "Out-of-range velocity rejected"
            ):
                tests_passed += 1

            print()


            # ----------------------------------------
            # TEST 5 — DISARM
            # ----------------------------------------

            print("TEST 5: DISARM")

            disarm_sequence = send_command(
                ser,
                CMD_DISARM
            )

            tests_total += 1

            if check_response(
                parser,
                ser,
                disarm_sequence,
                CMD_DISARM,
                MSG_ACK,
                STATUS_OK,
                "DISARM accepted"
            ):
                tests_passed += 1

            print()


            # ----------------------------------------
            # TEST 6 — REJECT VELOCITY WHEN DISARMED
            # ----------------------------------------

            print("TEST 6: MOTION COMMAND WHILE DISARMED")

            rejected_sequence = send_command(
                ser,
                CMD_SET_VELOCITY,
                velocity_payload
            )

            tests_total += 1

            if check_response(
                parser,
                ser,
                rejected_sequence,
                CMD_SET_VELOCITY,
                MSG_NACK,
                ERROR_NOT_ARMED,
                "Motion rejected while disarmed"
            ):
                tests_passed += 1

            print()


            # ----------------------------------------
            # TEST 7 — HEARTBEAT TIMEOUT
            # ----------------------------------------

            print("TEST 7: AUTOMATIC DISARM AFTER HEARTBEAT LOSS")

            send_heartbeat(ser)

            arm_sequence = send_command(
                ser,
                CMD_ARM
            )

            arm_response = parser.wait_response(
                ser,
                arm_sequence,
                CMD_ARM
            )

            if (
                arm_response is not None
                and arm_response["type"] == MSG_ACK
                and arm_response["payload"][1]
                    == STATUS_OUTPUT_INHIBITED
            ):

                print("[PASS] Re-armed with a valid heartbeat")

                # Stop sending heartbeats for longer than
                # the STM32's 500 ms watchdog timeout.
                parser.drain_for(
                    ser,
                    0.70
                )

                timeout_sequence = send_command(
                    ser,
                    CMD_SET_VELOCITY,
                    velocity_payload
                )

                tests_total += 1

                if check_response(
                    parser,
                    ser,
                    timeout_sequence,
                    CMD_SET_VELOCITY,
                    MSG_NACK,
                    ERROR_NOT_ARMED,
                    "Heartbeat timeout automatically disarmed"
                ):
                    tests_passed += 1

            else:

                print("[FAIL] Could not arm before timeout test")

                tests_total += 1

            print()


            # ----------------------------------------
            # TEST 8 — STOP
            # ----------------------------------------

            print("TEST 8: STOP")

            stop_sequence = send_command(
                ser,
                CMD_STOP
            )

            tests_total += 1

            if check_response(
                parser,
                ser,
                stop_sequence,
                CMD_STOP,
                MSG_ACK,
                STATUS_OK,
                "STOP accepted"
            ):
                tests_passed += 1


            # ----------------------------------------
            # FINAL SUMMARY
            # ----------------------------------------

            print()
            print("===================================")
            print(" COMMAND & SAFETY TEST SUMMARY")
            print("===================================")

            print(
                f"Tests passed: {tests_passed}/{tests_total}"
            )

            print(
                f"Valid UART frames: {parser.valid_frames}"
            )

            print(
                f"CRC errors: {parser.crc_errors}"
            )

            print(
                f"Bad headers: {parser.bad_headers}"
            )

            print()

            if (
                tests_passed == tests_total
                and parser.crc_errors == 0
                and parser.bad_headers == 0
            ):

                print("PHASE 3 COMMAND TEST: PASS")

            else:

                print("PHASE 3 COMMAND TEST: NOT FULLY VERIFIED")


    except serial.SerialException as error:

        print(f"UART connection error: {error}")


    except KeyboardInterrupt:

        print("\nTest stopped.")


if __name__ == "__main__":
    main()
