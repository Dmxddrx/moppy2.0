
#!/usr/bin/env python3

import serial
import time

UART_PORT = "/dev/ttyS0"
BAUD_RATE = 115200
TEST_COUNT = 5


def main():
    print("===================================")
    print("       MOPPY UART LINK TEST")
    print("===================================")

    try:
        with serial.Serial(
            port=UART_PORT,
            baudrate=BAUD_RATE,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=2.0,
            write_timeout=2.0
        ) as ser:

            time.sleep(0.2)
            ser.reset_input_buffer()

            print(f"Connected to {UART_PORT}")
            print(f"Baud rate: {BAUD_RATE}")
            print()

            successful = 0

            for attempt in range(1, TEST_COUNT + 1):
                print(f"[{attempt}/{TEST_COUNT}] Sending PING...")

                ser.write(b"PING\r\n")
                ser.flush()

                response = ser.readline().decode(
                    "ascii",
                    errors="replace"
                ).strip()

                if response == "PONG":
                    print("STM32 response: PONG [PASS]")
                    successful += 1
                else:
                    print(f"No valid response: {response!r}")

                time.sleep(0.5)

            print()
            print("===================================")
            print(f"Successful exchanges: {successful}/{TEST_COUNT}")

            if successful == TEST_COUNT:
                print("UART LINK: PASS")
            else:
                print("UART LINK: NOT FULLY VERIFIED")

    except serial.SerialException as error:
        print(f"UART connection error: {error}")

    except KeyboardInterrupt:
        print("\nTest stopped.")


if __name__ == "__main__":
    main()
