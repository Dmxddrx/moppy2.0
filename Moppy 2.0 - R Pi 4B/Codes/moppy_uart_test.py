
#!/usr/bin/env python3

import serial
import struct
import time

UART_PORT = "/dev/ttyS0"
BAUD_RATE = 115200

TEST_COUNT = 5
TIMEOUT_SECONDS = 2.0

SYNC = b"\xA5\x5A"
VERSION = 0x01

MSG_PING = 0x01
MSG_PONG = 0x02

MAX_PAYLOAD = 64


def crc16_ccitt_false(data):
    """CRC-16/CCITT-FALSE."""

    crc = 0xFFFF

    for byte in data:
        crc ^= byte << 8

        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF

    return crc


def build_frame(message_type, sequence, payload=b""):
    """Build a Moppy UART protocol v1 frame."""

    if len(payload) > MAX_PAYLOAD:
        raise ValueError("Payload exceeds protocol limit")

    body = (
        bytes([VERSION, message_type, len(payload)])
        + struct.pack("<H", sequence)
        + payload
    )

    crc = crc16_ccitt_false(body)

    return SYNC + body + struct.pack("<H", crc)


def read_frame(ser, timeout_seconds):
    """Read and validate one complete protocol frame."""

    buffer = bytearray()
    deadline = time.monotonic() + timeout_seconds

    while time.monotonic() < deadline:

        waiting = ser.in_waiting
        chunk = ser.read(max(1, waiting))

        if chunk:
            buffer.extend(chunk)

        while True:

            sync_position = buffer.find(SYNC)

            if sync_position < 0:
                # Retain a possible first sync byte.
                if buffer[-1:] == SYNC[:1]:
                    buffer[:] = buffer[-1:]
                else:
                    buffer.clear()

                break

            if sync_position > 0:
                del buffer[:sync_position]

            # Minimum header size.
            if len(buffer) < 7:
                break

            version = buffer[2]
            payload_length = buffer[4]

            if version != VERSION or payload_length > MAX_PAYLOAD:
                del buffer[0]
                continue

            frame_length = 7 + payload_length + 2

            if len(buffer) < frame_length:
                break

            packet = bytes(buffer[:frame_length])

            received_crc = struct.unpack(
                "<H",
                packet[-2:]
            )[0]

            calculated_crc = crc16_ccitt_false(
                packet[2:-2]
            )

            if received_crc != calculated_crc:
                del buffer[0]
                continue

            message_type = packet[3]

            payload = packet[7:-2]

            sequence = struct.unpack(
                "<H",
                packet[5:7]
            )[0]

            return {
                "type": message_type,
                "sequence": sequence,
                "payload": payload
            }

    return None


def main():

    print("===================================")
    print(" MOPPY BINARY UART LINK TEST")
    print("===================================")

    successful = 0

    try:

        with serial.Serial(
            port=UART_PORT,
            baudrate=BAUD_RATE,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.05,
            write_timeout=2.0
        ) as ser:

            time.sleep(0.2)

            ser.reset_input_buffer()
            ser.reset_output_buffer()

            print(f"Connected to {UART_PORT}")
            print(f"Baud rate: {BAUD_RATE}")
            print("Protocol: Moppy UART v1")
            print()

            for attempt in range(1, TEST_COUNT + 1):

                sequence = attempt

                print(
                    f"[{attempt}/{TEST_COUNT}] "
                    f"Sending binary PING "
                    f"(sequence={sequence})..."
                )

                packet = build_frame(
                    MSG_PING,
                    sequence
                )

                ser.write(packet)
                ser.flush()

                response = read_frame(
                    ser,
                    TIMEOUT_SECONDS
                )

                if response is None:

                    print("No valid response [FAIL]")

                elif (
                    response["type"] == MSG_PONG
                    and response["sequence"] == sequence
                    and len(response["payload"]) == 0
                ):

                    print(
                        "Binary PONG received "
                        f"(sequence={response['sequence']}) "
                        "[PASS]"
                    )

                    successful += 1

                else:

                    print(
                        "Unexpected frame [FAIL]: "
                        f"type=0x{response['type']:02X}, "
                        f"sequence={response['sequence']}, "
                        f"payload={response['payload'].hex()}"
                    )

                time.sleep(0.3)

            print()
            print("===================================")
            print(
                f"Successful exchanges: "
                f"{successful}/{TEST_COUNT}"
            )

            if successful == TEST_COUNT:
                print("BINARY UART LINK: PASS")
            else:
                print("BINARY UART LINK: NOT FULLY VERIFIED")

    except serial.SerialException as error:
        print(f"UART connection error: {error}")

    except KeyboardInterrupt:
        print("\nTest stopped.")


if __name__ == "__main__":
    main()
