
#!/usr/bin/env python3

import serial
import struct
import time


# ============================================================
# CONFIGURATION
# ============================================================

UART_PORT = "/dev/ttyS0"
BAUD_RATE = 115200

TEST_DURATION = 3.0
PING_INTERVAL = 0.75

MIN_TELEMETRY_FRAMES = 50

SYNC = b"\xA5\x5A"
VERSION = 0x01

MSG_PING = 0x01
MSG_PONG = 0x02
MSG_TELEMETRY = 0x10

MAX_PAYLOAD = 64

TELEMETRY_PAYLOAD_SIZE = 33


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
# BUILD UART FRAME
# ============================================================

def build_frame(message_type, sequence, payload=b""):

    if len(payload) > MAX_PAYLOAD:
        raise ValueError("Payload too large")

    body = (
        bytes([VERSION, message_type, len(payload)])
        + struct.pack("<H", sequence)
        + payload
    )

    crc = crc16_ccitt_false(body)

    return SYNC + body + struct.pack("<H", crc)


# ============================================================
# STREAM FRAME PARSER
# ============================================================

class UARTFrameParser:

    def __init__(self):

        self.buffer = bytearray()

        self.crc_errors = 0
        self.bad_headers = 0
        self.valid_frames = 0


    def feed(self, data):

        self.buffer.extend(data)

        frames = []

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


            frames.append({
                "type": message_type,
                "sequence": sequence,
                "payload": payload
            })


            del self.buffer[:frame_length]

            self.valid_frames += 1


        return frames


# ============================================================
# DECODE TELEMETRY PAYLOAD
# ============================================================

def decode_telemetry(payload):

    if len(payload) != TELEMETRY_PAYLOAD_SIZE:
        raise ValueError(
            f"Expected 33-byte telemetry payload, got {len(payload)}"
        )


    timestamp_ms = struct.unpack_from(
        "<I",
        payload,
        0
    )[0]


    enc1, enc2 = struct.unpack_from(
        "<HH",
        payload,
        4
    )


    delta1, delta2 = struct.unpack_from(
        "<hh",
        payload,
        8
    )


    flags = payload[12]


    mpu = struct.unpack_from(
        "<7h",
        payload,
        13
    )


    hmc = struct.unpack_from(
        "<3h",
        payload,
        27
    )


    return {
        "timestamp_ms": timestamp_ms,

        "encoder1": enc1,
        "encoder2": enc2,

        "encoder1_delta": delta1,
        "encoder2_delta": delta2,

        "mpu_valid": bool(flags & 0x01),
        "hmc_valid": bool(flags & 0x02),

        "mpu_ax": mpu[0],
        "mpu_ay": mpu[1],
        "mpu_az": mpu[2],

        "mpu_temperature_raw": mpu[3],

        "mpu_gx": mpu[4],
        "mpu_gy": mpu[5],
        "mpu_gz": mpu[6],

        "hmc_mx": hmc[0],
        "hmc_my": hmc[1],
        "hmc_mz": hmc[2]
    }


# ============================================================
# MAIN TEST
# ============================================================

def main():

    print("===================================")
    print(" MOPPY TELEMETRY LINK TEST")
    print("===================================")

    telemetry_count = 0

    ping_sent = set()
    pong_received = set()

    telemetry_errors = 0

    first_timestamp = None
    last_timestamp = None

    last_ping_time = 0.0

    next_sequence = 1

    parser = UARTFrameParser()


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

            print(f"UART: {UART_PORT}")
            print(f"Baud rate: {BAUD_RATE}")
            print("Protocol: Moppy UART v1")
            print("Telemetry target: 50 Hz")
            print()


            start_time = time.monotonic()
            deadline = start_time + TEST_DURATION


            while time.monotonic() < deadline:

                now = time.monotonic()


                # ------------------------------------
                # PERIODIC BINARY PING
                # ------------------------------------

                if (
                    now - last_ping_time >= PING_INTERVAL
                    and len(ping_sent) < 4
                ):

                    sequence = next_sequence
                    next_sequence += 1

                    packet = build_frame(
                        MSG_PING,
                        sequence
                    )

                    ser.write(packet)
                    ser.flush()

                    ping_sent.add(sequence)

                    last_ping_time = now

                    print(
                        f"[PING] Sent sequence={sequence}"
                    )


                # ------------------------------------
                # RECEIVE UART DATA
                # ------------------------------------

                chunk = ser.read(256)

                if not chunk:
                    continue


                frames = parser.feed(chunk)


                for frame in frames:

                    message_type = frame["type"]
                    sequence = frame["sequence"]
                    payload = frame["payload"]


                    # --------------------------------
                    # PONG
                    # --------------------------------

                    if message_type == MSG_PONG:

                        if len(payload) == 0 and sequence in ping_sent:

                            pong_received.add(sequence)

                            print(
                                f"[PONG] Received sequence={sequence} [PASS]"
                            )


                    # --------------------------------
                    # TELEMETRY
                    # --------------------------------

                    elif message_type == MSG_TELEMETRY:

                        try:

                            data = decode_telemetry(payload)

                        except ValueError as error:

                            telemetry_errors += 1

                            print(
                                f"[TELEMETRY] Decode error: {error}"
                            )

                            continue


                        telemetry_count += 1

                        timestamp = data["timestamp_ms"]


                        if first_timestamp is None:
                            first_timestamp = timestamp

                        last_timestamp = timestamp


                        # Display first three samples.
                        if telemetry_count <= 3:

                            print()
                            print(
                                f"[TELEMETRY {telemetry_count}] "
                                f"Sequence={sequence}"
                            )

                            print(
                                f"  Timestamp: {timestamp} ms"
                            )

                            print(
                                f"  Encoder 1: {data['encoder1']} "
                                f"(delta {data['encoder1_delta']})"
                            )

                            print(
                                f"  Encoder 2: {data['encoder2']} "
                                f"(delta {data['encoder2_delta']})"
                            )

                            print(
                                f"  MPU valid: {data['mpu_valid']}"
                            )

                            print(
                                f"  HMC valid: {data['hmc_valid']}"
                            )

                            print(
                                f"  MPU raw: "
                                f"AX={data['mpu_ax']} "
                                f"AY={data['mpu_ay']} "
                                f"AZ={data['mpu_az']}"
                            )

                            print(
                                f"  Gyro raw: "
                                f"GX={data['mpu_gx']} "
                                f"GY={data['mpu_gy']} "
                                f"GZ={data['mpu_gz']}"
                            )

                            print(
                                f"  HMC raw: "
                                f"MX={data['hmc_mx']} "
                                f"MY={data['hmc_my']} "
                                f"MZ={data['hmc_mz']}"
                            )

                            print()


            # ----------------------------------------
            # TEST SUMMARY
            # ----------------------------------------

            print()
            print("===================================")
            print(" TELEMETRY TEST SUMMARY")
            print("===================================")

            print(
                f"Valid UART frames: {parser.valid_frames}"
            )

            print(
                f"Telemetry frames: {telemetry_count}"
            )

            print(
                f"CRC errors: {parser.crc_errors}"
            )

            print(
                f"Bad headers: {parser.bad_headers}"
            )

            print(
                f"Telemetry decode errors: {telemetry_errors}"
            )

            print(
                f"PING/PONG exchanges: "
                f"{len(pong_received)}/{len(ping_sent)}"
            )

            if first_timestamp is not None:

                print(
                    f"First STM32 timestamp: {first_timestamp} ms"
                )

                print(
                    f"Last STM32 timestamp: {last_timestamp} ms"
                )


            print()

            telemetry_pass = (
                telemetry_count >= MIN_TELEMETRY_FRAMES
            )

            crc_pass = parser.crc_errors == 0

            decode_pass = telemetry_errors == 0

            ping_pass = (
                len(ping_sent) > 0
                and len(pong_received) == len(ping_sent)
            )


            if (
                telemetry_pass
                and crc_pass
                and decode_pass
                and ping_pass
            ):

                print("PHASE 2 TELEMETRY TEST: PASS")

            else:

                print("PHASE 2 TELEMETRY TEST: NOT FULLY VERIFIED")


    except serial.SerialException as error:

        print(f"UART connection error: {error}")


    except KeyboardInterrupt:

        print("\nTest stopped.")


if __name__ == "__main__":
    main()
