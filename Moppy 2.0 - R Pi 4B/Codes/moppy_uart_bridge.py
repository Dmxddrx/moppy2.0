#!/usr/bin/env python3
"""Persistent Raspberry Pi <-> STM32 UART bridge for Moppy 2.0.

Protocol: Moppy UART v1, 115200 8N1, CRC-16/CCITT-FALSE.

Only this module's worker thread reads/writes the serial port.  It sends
heartbeats every 100 ms, sends periodic PINGs for link monitoring, parses
telemetry, and matches ACK/NACK responses to command sequence numbers.

The bridge does not enable motor outputs.  The STM32 firmware must retain
CONTROL_MANAGER_ALLOW_DRIVE_OUTPUT == 0U during Phase 4.
"""

from __future__ import annotations

import queue
import struct
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Optional

try:
    import serial
except ImportError:  # Allows parser-only tests without pyserial installed.
    serial = None  # type: ignore[assignment]


# ---------------------------------------------------------------------------
# UART / protocol configuration
# ---------------------------------------------------------------------------

DEFAULT_UART_PORT = "/dev/ttyS0"
DEFAULT_BAUD_RATE = 115200
READ_TIMEOUT_S = 0.02
WRITE_TIMEOUT_S = 0.5
RECONNECT_INTERVAL_S = 1.0
HEARTBEAT_INTERVAL_S = 0.10  # 10 Hz; STM32 watchdog is 500 ms.
PING_INTERVAL_S = 1.0
LINK_TIMEOUT_S = 2.0
MAX_PAYLOAD = 64
TELEMETRY_PAYLOAD_SIZE = 33

SYNC = b"\xA5\x5A"
VERSION = 0x01

MSG_PING = 0x01
MSG_PONG = 0x02
MSG_TELEMETRY = 0x10
MSG_COMMAND = 0x20
MSG_ACK = 0x21
MSG_NACK = 0x22
MSG_HEARTBEAT = 0x30

CMD_ARM = 0x01
CMD_DISARM = 0x02
CMD_STOP = 0x03
CMD_SET_VELOCITY = 0x10

STATUS_OK = 0x00
STATUS_OUTPUT_INHIBITED = 0x01
STATUS_ARM_PENDING = 0x02

ERROR_BAD_LENGTH = 0x80
ERROR_UNKNOWN_OPCODE = 0x81
ERROR_NOT_ARMED = 0x82
ERROR_HEARTBEAT_REQUIRED = 0x83
ERROR_OUT_OF_RANGE = 0x84
ERROR_BAD_HEARTBEAT = 0x85


# ---------------------------------------------------------------------------
# Protocol helpers
# ---------------------------------------------------------------------------

def crc16_ccitt_false(data: bytes) -> int:
    """Return CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF, xorout=0)."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def build_frame(message_type: int, sequence: int, payload: bytes = b"") -> bytes:
    if not 0 <= message_type <= 0xFF:
        raise ValueError("message_type must fit in uint8")
    if not 0 <= sequence <= 0xFFFF:
        raise ValueError("sequence must fit in uint16")
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f"payload exceeds {MAX_PAYLOAD} bytes")

    body = bytes((VERSION, message_type, len(payload)))
    body += struct.pack("<H", sequence)
    body += payload
    return SYNC + body + struct.pack("<H", crc16_ccitt_false(body))


def decode_telemetry(payload: bytes) -> dict[str, Any]:
    """Decode the STM32's fixed 33-byte telemetry payload."""
    if len(payload) != TELEMETRY_PAYLOAD_SIZE:
        raise ValueError(
            f"Expected {TELEMETRY_PAYLOAD_SIZE}-byte telemetry payload, "
            f"received {len(payload)} bytes"
        )

    timestamp_ms = struct.unpack_from("<I", payload, 0)[0]
    encoder1, encoder2 = struct.unpack_from("<HH", payload, 4)
    encoder1_delta, encoder2_delta = struct.unpack_from("<hh", payload, 8)
    flags = payload[12]
    mpu = struct.unpack_from("<7h", payload, 13)
    hmc = struct.unpack_from("<3h", payload, 27)

    return {
        "timestamp_ms": timestamp_ms,
        "encoder1": encoder1,
        "encoder2": encoder2,
        "encoder1_delta": encoder1_delta,
        "encoder2_delta": encoder2_delta,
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
        "hmc_mz": hmc[2],
    }


class UARTFrameParser:
    """Incremental parser for arbitrary UART read chunk boundaries."""

    def __init__(self) -> None:
        self.buffer = bytearray()
        self.crc_errors = 0
        self.bad_headers = 0
        self.valid_frames = 0

    def reset(self) -> None:
        self.buffer.clear()

    def feed(self, data: bytes) -> list[dict[str, Any]]:
        if data:
            self.buffer.extend(data)

        frames: list[dict[str, Any]] = []

        while True:
            sync_position = self.buffer.find(SYNC)
            if sync_position < 0:
                # Preserve a trailing 0xA5 in case the next read begins 0x5A.
                if self.buffer[-1:] == SYNC[:1]:
                    self.buffer[:] = self.buffer[-1:]
                else:
                    self.buffer.clear()
                break

            if sync_position > 0:
                del self.buffer[:sync_position]

            # Sync (2) + fixed header (5) = 7 bytes before payload/CRC.
            if len(self.buffer) < 7:
                break

            version = self.buffer[2]
            message_type = self.buffer[3]
            payload_length = self.buffer[4]

            if version != VERSION or payload_length > MAX_PAYLOAD:
                self.bad_headers += 1
                del self.buffer[0]
                continue

            frame_length = 9 + payload_length
            if len(self.buffer) < frame_length:
                break

            packet = bytes(self.buffer[:frame_length])
            received_crc = struct.unpack("<H", packet[-2:])[0]
            calculated_crc = crc16_ccitt_false(packet[2:-2])

            if received_crc != calculated_crc:
                self.crc_errors += 1
                # Move one byte to allow recovery on a later sync marker.
                del self.buffer[0]
                continue

            sequence = struct.unpack("<H", packet[5:7])[0]
            payload = packet[7:-2]
            frames.append({
                "type": message_type,
                "sequence": sequence,
                "payload": payload,
            })
            del self.buffer[:frame_length]
            self.valid_frames += 1

        return frames


@dataclass
class _Request:
    message_type: int
    payload: bytes
    expected_type: Optional[int]
    opcode: Optional[int]
    timeout_s: float
    require_connection: bool
    event: threading.Event = field(default_factory=threading.Event)
    sequence: Optional[int] = None
    deadline: float = 0.0
    response: Optional[dict[str, Any]] = None
    error: Optional[BaseException] = None


# ---------------------------------------------------------------------------
# Persistent UART bridge
# ---------------------------------------------------------------------------

class MoppyUARTBridge:
    """Own the STM32 UART link from one background I/O thread.

    Public command methods are synchronous and return a response dictionary:
      {"type": MSG_ACK or MSG_NACK, "sequence": int,
       "opcode": int, "status": int, "accepted": bool}

    Use get_latest_telemetry() to retrieve a snapshot of the latest sensor
    values.  is_connected is based on recent valid STM32 frames (telemetry or
    PONG), not merely on whether Linux allowed the serial port to open.
    """

    def __init__(
        self,
        port: str = DEFAULT_UART_PORT,
        baudrate: int = DEFAULT_BAUD_RATE,
        link_timeout_s: float = LINK_TIMEOUT_S,
    ) -> None:
        self.port = port
        self.baudrate = baudrate
        self.link_timeout_s = link_timeout_s

        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._request_queue: queue.Queue[_Request] = queue.Queue(maxsize=16)
        self._state_lock = threading.Lock()
        self._telemetry_lock = threading.Lock()
        self._latest_telemetry: Optional[dict[str, Any]] = None
        self._latest_telemetry_rx_time = 0.0

        # Serial access is confined to the worker thread.
        self._ser: Any = None
        self._serial_open = False
        self._last_rx_time = 0.0
        self._last_error: Optional[str] = None
        self._sequence = 1
        self._pending: dict[int, _Request] = {}
        self._parser = UARTFrameParser()

        self._stats: dict[str, int] = {
            "serial_open_attempts": 0,
            "serial_open_failures": 0,
            "reconnects": 0,
            "tx_frames": 0,
            "rx_frames": 0,
            "heartbeats_sent": 0,
            "pings_sent": 0,
            "pongs_received": 0,
            "telemetry_frames": 0,
            "telemetry_decode_errors": 0,
            "ack_frames": 0,
            "nack_frames": 0,
            "unmatched_responses": 0,
            "malformed_responses": 0,
            "request_timeouts": 0,
        }

    # ----- Lifecycle -----------------------------------------------------

    def start(self) -> "MoppyUARTBridge":
        if serial is None:
            raise RuntimeError(
                "pyserial is not installed. Install it with: "
                "python3 -m pip install --user pyserial"
            )
        if self._thread and self._thread.is_alive():
            return self

        self._stop_event.clear()
        self._thread = threading.Thread(
            target=self._worker,
            name="MoppyUARTBridge",
            daemon=True,
        )
        self._thread.start()
        return self

    def close(self, send_stop: bool = True, timeout_s: float = 1.0) -> None:
        """Best-effort STOP, then close the worker and serial port."""
        if not self._thread or not self._thread.is_alive():
            self._stop_event.set()
            return

        if send_stop and self.is_connected:
            try:
                response = self.stop(timeout_s=timeout_s)
                if response["type"] != MSG_ACK:
                    self._set_last_error("STOP was not acknowledged during shutdown")
            except Exception as exc:  # Shutdown must still close the port.
                self._set_last_error(f"Shutdown STOP failed: {exc}")

        self._stop_event.set()
        self._thread.join(timeout=max(2.0, timeout_s + 1.0))

    def __enter__(self) -> "MoppyUARTBridge":
        return self.start()

    def __exit__(self, exc_type: Any, exc: Any, traceback: Any) -> None:
        self.close(send_stop=True)

    # ----- Link state / telemetry / diagnostics ------------------------

    @property
    def is_running(self) -> bool:
        return bool(self._thread and self._thread.is_alive())

    @property
    def is_connected(self) -> bool:
        now = time.monotonic()
        with self._state_lock:
            return (
                self._serial_open
                and self._last_rx_time > 0.0
                and (now - self._last_rx_time) <= self.link_timeout_s
            )

    def get_latest_telemetry(self) -> Optional[dict[str, Any]]:
        with self._telemetry_lock:
            if self._latest_telemetry is None:
                return None
            return dict(self._latest_telemetry)

    def get_status(self) -> dict[str, Any]:
        now = time.monotonic()
        with self._state_lock:
            serial_open = self._serial_open
            last_rx = self._last_rx_time
            last_error = self._last_error
            stats = dict(self._stats)

        with self._telemetry_lock:
            telemetry_age = (
                None
                if self._latest_telemetry_rx_time <= 0.0
                else max(0.0, now - self._latest_telemetry_rx_time)
            )

        return {
            "port": self.port,
            "baudrate": self.baudrate,
            "running": self.is_running,
            "serial_open": serial_open,
            "connected": (
                serial_open
                and last_rx > 0.0
                and (now - last_rx) <= self.link_timeout_s
            ),
            "last_rx_age_s": (
                None if last_rx <= 0.0 else max(0.0, now - last_rx)
            ),
            "telemetry_age_s": telemetry_age,
            "last_error": last_error,
            "parser_valid_frames": self._parser.valid_frames,
            "parser_crc_errors": self._parser.crc_errors,
            "parser_bad_headers": self._parser.bad_headers,
            "stats": stats,
        }

    # ----- Public commands ----------------------------------------------

    def ping(self, timeout_s: float = 1.0) -> dict[str, Any]:
        request = _Request(
            message_type=MSG_PING,
            payload=b"",
            expected_type=MSG_PONG,
            opcode=None,
            timeout_s=timeout_s,
            require_connection=False,
        )
        response = self._submit(request)
        return response

    def arm(self, timeout_s: float = 1.0) -> dict[str, Any]:
        return self._command(CMD_ARM, b"", timeout_s)

    def disarm(self, timeout_s: float = 1.0) -> dict[str, Any]:
        return self._command(CMD_DISARM, b"", timeout_s)

    def stop(self, timeout_s: float = 1.0) -> dict[str, Any]:
        return self._command(CMD_STOP, b"", timeout_s)

    def set_velocity(
        self,
        linear_mm_s: int,
        angular_cdeg_s: int,
        timeout_s: float = 1.0,
    ) -> dict[str, Any]:
        """Send a signed int16 velocity request.

        The STM32 remains the authority for its configured motion limits
        (currently +/-150 mm/s and +/-3000 centidegrees/s).  Values outside
        int16 range are rejected here before transmission.
        """
        if isinstance(linear_mm_s, bool) or not isinstance(linear_mm_s, int):
            raise TypeError("linear_mm_s must be an integer")
        if isinstance(angular_cdeg_s, bool) or not isinstance(angular_cdeg_s, int):
            raise TypeError("angular_cdeg_s must be an integer")
        if not -32768 <= linear_mm_s <= 32767:
            raise ValueError("linear_mm_s must fit in signed int16")
        if not -32768 <= angular_cdeg_s <= 32767:
            raise ValueError("angular_cdeg_s must fit in signed int16")

        payload = struct.pack("<hh", linear_mm_s, angular_cdeg_s)
        return self._command(CMD_SET_VELOCITY, payload, timeout_s)

    def _command(
        self,
        opcode: int,
        extra_payload: bytes,
        timeout_s: float,
    ) -> dict[str, Any]:
        request = _Request(
            message_type=MSG_COMMAND,
            payload=bytes((opcode,)) + extra_payload,
            expected_type=None,  # Either ACK or NACK is a valid response.
            opcode=opcode,
            timeout_s=timeout_s,
            require_connection=True,
        )
        return self._submit(request)

    def _submit(self, request: _Request) -> dict[str, Any]:
        if not self.is_running:
            raise RuntimeError("Bridge is not running; call start() first")
        if request.timeout_s <= 0.0:
            raise ValueError("timeout_s must be positive")

        try:
            self._request_queue.put(request, timeout=0.25)
        except queue.Full as exc:
            raise RuntimeError("UART command queue is full") from exc

        # Allow a small margin for the worker to dequeue the request.
        if not request.event.wait(request.timeout_s + 0.5):
            raise TimeoutError("Timed out waiting for UART response")
        if request.error is not None:
            raise request.error
        if request.response is None:
            raise RuntimeError("UART request completed without a response")
        return dict(request.response)

    # ----- Worker thread -------------------------------------------------

    def _worker(self) -> None:
        next_heartbeat = 0.0
        next_ping = 0.0
        was_opened_once = False

        try:
            while not self._stop_event.is_set():
                if self._ser is None:
                    if not self._try_open_serial():
                        self._stop_event.wait(RECONNECT_INTERVAL_S)
                        continue

                    if was_opened_once:
                        self._increment_stat("reconnects")
                    was_opened_once = True
                    self._parser.reset()
                    next_heartbeat = 0.0
                    next_ping = 0.0

                now = time.monotonic()

                try:
                    if now >= next_heartbeat:
                        self._send_heartbeat()
                        next_heartbeat = now + HEARTBEAT_INTERVAL_S

                    if now >= next_ping:
                        self._send_periodic_ping()
                        next_ping = now + PING_INTERVAL_S

                    self._process_queued_requests()

                    chunk = self._ser.read(256)
                    if chunk:
                        for frame in self._parser.feed(chunk):
                            self._handle_frame(frame)

                    self._expire_pending_requests()

                except Exception as exc:
                    if serial is not None and isinstance(
                        exc, (serial.SerialException, OSError)
                    ):
                        self._disconnect(f"UART I/O error: {exc}")
                    else:
                        self._set_last_error(f"UART worker error: {exc}")
                        # An unexpected worker error is not safe to ignore.
                        self._disconnect(f"UART worker stopped link: {exc}")
                        self._stop_event.wait(RECONNECT_INTERVAL_S)

        finally:
            self._fail_all_pending(ConnectionError("UART bridge is stopping"))
            self._close_serial()
            with self._state_lock:
                self._serial_open = False

    def _try_open_serial(self) -> bool:
        if serial is None:
            self._set_last_error("pyserial is not installed")
            return False

        self._increment_stat("serial_open_attempts")
        try:
            # exclusive=True asks Linux to prevent another process from
            # opening this UART at the same time.
            self._ser = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=READ_TIMEOUT_S,
                write_timeout=WRITE_TIMEOUT_S,
                exclusive=True,
            )
            try:
                self._ser.reset_input_buffer()
                self._ser.reset_output_buffer()
            except (AttributeError, OSError):
                pass

            with self._state_lock:
                self._serial_open = True
                # A reopened file descriptor is not proof of an active MCU.
                # Require a fresh valid frame before reporting link-up.
                self._last_rx_time = 0.0
                self._last_error = None
            print(f"[UART] Opened {self.port} at {self.baudrate} baud (exclusive)")
            return True

        except TypeError as exc:
            self._increment_stat("serial_open_failures")
            self._set_last_error(
                "Installed pyserial does not support exclusive=True; "
                "update pyserial to a current version"
            )
            self._close_serial()
            return False
        except Exception as exc:
            self._increment_stat("serial_open_failures")
            self._set_last_error(f"Cannot open {self.port}: {exc}")
            self._close_serial()
            return False

    def _close_serial(self) -> None:
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None
        with self._state_lock:
            self._serial_open = False

    def _disconnect(self, reason: str) -> None:
        self._set_last_error(reason)
        self._close_serial()
        self._fail_all_pending(ConnectionError(reason))

    def _send_bytes(self, packet: bytes) -> None:
        if self._ser is None:
            raise ConnectionError("UART serial port is not open")
        written = self._ser.write(packet)
        if written != len(packet):
            raise OSError(f"Short UART write: {written}/{len(packet)} bytes")
        self._increment_stat("tx_frames")

    def _send_heartbeat(self) -> None:
        sequence = self._next_sequence()
        self._send_bytes(build_frame(MSG_HEARTBEAT, sequence))
        self._increment_stat("heartbeats_sent")

    def _send_periodic_ping(self) -> None:
        sequence = self._next_sequence()
        self._send_bytes(build_frame(MSG_PING, sequence))
        self._increment_stat("pings_sent")

    def _process_queued_requests(self) -> None:
        # Keep command submission responsive without allowing an unbounded
        # burst to starve UART reads or the 100 ms heartbeat schedule.
        for _ in range(8):
            try:
                request = self._request_queue.get_nowait()
            except queue.Empty:
                return

            if request.require_connection and not self.is_connected:
                request.error = ConnectionError(
                    "STM32 link is not responsive; no recent valid frame received"
                )
                request.event.set()
                continue

            sequence = self._next_sequence()
            request.sequence = sequence
            request.deadline = time.monotonic() + request.timeout_s
            self._pending[sequence] = request

            try:
                self._send_bytes(build_frame(
                    request.message_type,
                    sequence,
                    request.payload,
                ))
            except Exception:
                self._pending.pop(sequence, None)
                raise

    def _handle_frame(self, frame: dict[str, Any]) -> None:
        now = time.monotonic()
        message_type = frame["type"]
        sequence = frame["sequence"]
        payload = frame["payload"]

        with self._state_lock:
            self._last_rx_time = now
            self._stats["rx_frames"] += 1

        if message_type == MSG_TELEMETRY:
            try:
                telemetry = decode_telemetry(payload)
            except ValueError:
                self._increment_stat("telemetry_decode_errors")
                return

            with self._telemetry_lock:
                self._latest_telemetry = telemetry
                self._latest_telemetry_rx_time = now
            self._increment_stat("telemetry_frames")
            return

        if message_type == MSG_PONG:
            self._increment_stat("pongs_received")
            request = self._pending.get(sequence)
            if request is not None and request.expected_type == MSG_PONG:
                self._pending.pop(sequence, None)
                request.response = {
                    "type": MSG_PONG,
                    "sequence": sequence,
                    "payload": payload,
                }
                request.event.set()
            return

        if message_type in (MSG_ACK, MSG_NACK):
            self._increment_stat("ack_frames" if message_type == MSG_ACK else "nack_frames")
            if len(payload) != 2:
                self._increment_stat("malformed_responses")
                return

            opcode, status = payload[0], payload[1]
            request = self._pending.get(sequence)
            if (
                request is None
                or request.message_type != MSG_COMMAND
                or request.opcode != opcode
            ):
                self._increment_stat("unmatched_responses")
                return

            self._pending.pop(sequence, None)
            request.response = {
                "type": message_type,
                "sequence": sequence,
                "opcode": opcode,
                "status": status,
                "accepted": message_type == MSG_ACK,
            }
            request.event.set()
            return

    def _expire_pending_requests(self) -> None:
        now = time.monotonic()
        expired = [
            sequence
            for sequence, request in self._pending.items()
            if now >= request.deadline
        ]
        for sequence in expired:
            request = self._pending.pop(sequence)
            request.error = TimeoutError(
                f"No response for UART request sequence={sequence}"
            )
            request.event.set()
            self._increment_stat("request_timeouts")

    def _fail_all_pending(self, error: BaseException) -> None:
        pending = list(self._pending.values())
        self._pending.clear()
        for request in pending:
            request.error = error
            request.event.set()

    # ----- Small internal utilities ------------------------------------

    def _next_sequence(self) -> int:
        sequence = self._sequence
        self._sequence = (self._sequence + 1) & 0xFFFF
        if self._sequence == 0:
            self._sequence = 1
        return sequence

    def _increment_stat(self, key: str) -> None:
        with self._state_lock:
            self._stats[key] = self._stats.get(key, 0) + 1

    def _set_last_error(self, message: str) -> None:
        with self._state_lock:
            self._last_error = message


if __name__ == "__main__":
    bridge = MoppyUARTBridge()
    bridge.start()
    print("Moppy UART bridge running. Press Ctrl+C to stop.")
    try:
        while True:
            time.sleep(2.0)
            status = bridge.get_status()
            print(
                f"[LINK] connected={status['connected']} "
                f"rx={status['stats']['rx_frames']} "
                f"telemetry={status['stats']['telemetry_frames']} "
                f"crc_errors={status['parser_crc_errors']}"
            )
    except KeyboardInterrupt:
        print("\nStopping bridge...")
    finally:
        bridge.close(send_stop=True)
        print("Bridge stopped.")
