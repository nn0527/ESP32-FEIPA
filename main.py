"""Periodically transmit a fixed binary test frame over ESP32 UART2."""

from machine import Pin, UART
from time import sleep_ms, ticks_add, ticks_diff, ticks_ms


# UART configuration
UART_ID = 2
TX_PIN = 17
RX_PIN = 16
BAUDRATE = 115200
SEND_INTERVAL_MS = 1000

# Frame format: AA 55 distance_high distance_low reserved 0D 0A
DISTANCE_MM = 200
RESERVED_BYTE = 0x00


def build_distance_frame(distance_mm):
    """Build a frame with distance encoded as unsigned 16-bit big-endian."""
    if not 0 <= distance_mm <= 0xFFFF:
        raise ValueError("distance_mm must be between 0 and 65535")

    return bytes(
        (
            0xAA,
            0x55,
            (distance_mm >> 8) & 0xFF,
            distance_mm & 0xFF,
            RESERVED_BYTE,
            0x0D,
            0x0A,
        )
    )


TEST_FRAME = build_distance_frame(DISTANCE_MM)


def format_hex(data):
    """Return bytes as a human-readable uppercase hexadecimal string."""
    return " ".join("%02X" % byte for byte in data)


def initialize_uart():
    """Create the UART instance and report initialization failures clearly."""
    try:
        return UART(
            UART_ID,
            baudrate=BAUDRATE,
            bits=8,
            parity=None,
            stop=1,
            tx=Pin(TX_PIN),
            rx=Pin(RX_PIN),
        )
    except Exception as error:
        print("UART initialization failed:", error)
        return None


def send_test_frame(uart, sequence_number):
    """Send one frame and verify the UART driver accepted all bytes."""
    try:
        sent_bytes = uart.write(TEST_FRAME)
    except Exception as error:
        print("UART send failed for frame {}: {}".format(sequence_number, error))
        return False

    if sent_bytes != len(TEST_FRAME):
        accepted_bytes = 0 if sent_bytes is None else sent_bytes
        print(
            "UART send incomplete for frame {}: {}/{} bytes".format(
                sequence_number, accepted_bytes, len(TEST_FRAME)
            )
        )
        return False

    print(
        "Frame {} sent ({} bytes): {}".format(
            sequence_number, sent_bytes, format_hex(TEST_FRAME)
        )
    )
    return True


def main():
    uart = initialize_uart()
    if uart is None:
        return

    print(
        "UART{} ready: TX=GPIO{}, RX=GPIO{}, {} baud".format(
            UART_ID, TX_PIN, RX_PIN, BAUDRATE
        )
    )
    print("Sending every {} ms: {}".format(SEND_INTERVAL_MS, format_hex(TEST_FRAME)))

    sequence_number = 0
    next_send_at = ticks_ms()

    while True:
        wait_ms = ticks_diff(next_send_at, ticks_ms())
        if wait_ms > 0:
            sleep_ms(wait_ms)

        sequence_number += 1
        send_test_frame(uart, sequence_number)

        # Keep the cadence anchored to the original schedule after each send.
        next_send_at = ticks_add(next_send_at, SEND_INTERVAL_MS)
        if ticks_diff(next_send_at, ticks_ms()) <= 0:
            next_send_at = ticks_add(ticks_ms(), SEND_INTERVAL_MS)


try:
    main()
except KeyboardInterrupt:
    print("UART test sender stopped.")
