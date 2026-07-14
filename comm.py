"""
comm.py — K230 ↔ STM32 UART communication protocol (VisionPacket)

Frame format (fixed 8 bytes for minimum latency):
  [0]     SYNC        0xBB
  [1]     State        0=tracking, 1=t_junction, 2=cross, ...
  [2]     Steering     signed int8 (-128..127)
  [3:4]   Speed        uint16 big-endian (0..1000)
  [5:6]   Reserved
  [7]     Checksum     XOR of bytes [1..6]

Bidirectional: K230 sends commands, receives obstacle alerts from STM32.
"""

import struct
from machine import UART

# ── Constants ──────────────────────────────────────────────────────

SYNC_BYTE     = 0xBB
FRAME_SIZE    = 8

# State codes (must match STM32 side)
STATE_CODES = {
    'normal_tracking': 0,
    't_junction':      1,
    'crossroad':       2,
    'roundabout':      3,
    'obstacle_avoid':  4,
    'finish_stop':     5,
}


class Communicator:
    """Handles K230 ↔ STM32 serial communication."""

    def __init__(self, uart_class, baudrate, uart_id=2,
                 tx_pin=None, rx_pin=None):
        """
        Initialise UART2 for communication with STM32.
        On K230 CanMV, UART2 default pins:
          TX → IO4
          RX → IO5
        """
        self.uart = uart_class(uart_id, baudrate,
                               tx=tx_pin, rx=rx_pin)
        self.rx_buf = bytearray(FRAME_SIZE * 4)  # buffer for incoming

    def send_command(self, state, steering, speed):
        """Send control command to STM32."""
        state_code = STATE_CODES.get(state, 0)
        steer_byte = max(-128, min(127, int(steering)))
        speed_word = max(0, min(1000, int(speed)))

        frame = bytearray(FRAME_SIZE)
        frame[0] = SYNC_BYTE
        frame[1] = state_code
        frame[2] = steer_byte & 0xFF
        frame[3] = (speed_word >> 8) & 0xFF
        frame[4] = speed_word & 0xFF
        frame[5] = 0  # reserved
        frame[6] = 0  # reserved

        # XOR checksum over bytes [1..6]
        chk = 0
        for i in range(1, 7):
            chk ^= frame[i]
        frame[7] = chk

        self.uart.write(frame)

    def receive(self):
        """
        Check for incoming message from STM32.
        Returns dict or None if no complete frame available.
        """
        if self.uart.any() < FRAME_SIZE:
            return None

        # Read available bytes
        raw = self.uart.read(self.uart.any())
        if raw is None or len(raw) < FRAME_SIZE:
            return None

        # Search for SYNC byte
        for i in range(len(raw) - FRAME_SIZE + 1):
            if raw[i] == SYNC_BYTE:
                frame = raw[i:i + FRAME_SIZE]

                # Verify checksum
                chk = 0
                for j in range(1, 7):
                    chk ^= frame[j]
                if chk != frame[7]:
                    continue    # corrupt, skip

                # Parse
                msg_type = frame[1]
                if msg_type == 0x30:    # obstacle alert
                    dist = (frame[2] << 8) | frame[3]
                    return {'type': 'OA', 'distance_mm': dist}
                elif msg_type == 0x21:   # status reply
                    return {'type': 'STATUS', 'code': frame[2]}

        return None

    def available(self):
        """Number of bytes waiting in RX buffer."""
        return self.uart.any()

    def flush(self):
        """Clear RX buffer."""
        while self.uart.any():
            self.uart.read(1)
