"""
K230 Vision Track & Obstacle Avoidance System
==============================================
K230 AIoT 处理器视觉循迹与自主避障系统

Author:  YUKI (黄旭)
Board:   Canaan K230 (CanMV)
MCU:     STM32F103C8T6 (motion controller, connected via UART)

Architecture:
  Image → image_proc.py → fsm.py → pid.py → UART → STM32 → Motors
            ↑                          ↓
            └── camera.py         comm.py ──┘
"""

import sensor
import time
import image
from machine import UART

from camera import Camera
from image_proc import ImageProcessor
from fsm import StateMachine
from pid import PID
from comm import Communicator

# ── Configuration ──────────────────────────────────────────────────

UART_BAUD    = 115200
LOOP_MS      = 20          # 50 Hz control loop
IMG_WIDTH    = 320
IMG_HEIGHT  = 240

# ── Initialisation ─────────────────────────────────────────────────

def main():
    print("[K230] Vision tracking system starting...")

    # Hardware init
    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(sensor.QVGA)       # 320×240
    sensor.set_auto_whitebal(True)
    sensor.set_auto_gain(True)
    sensor.skip_frames(30)

    # Component init
    cam     = Camera(sensor, IMG_WIDTH, IMG_HEIGHT)
    img_proc = ImageProcessor(IMG_WIDTH, IMG_HEIGHT)
    fsm     = StateMachine()
    pid_ctrl = PID(kp=0.7, ki=0.02, kd=0.12, i_limit=150, o_limit=300)
    comm    = Communicator(UART.UART2, UART_BAUD)

    print("[K230] All subsystems initialised. Entering main loop.")

    last_tick = time.ticks_ms()

    while True:
        now = time.ticks_ms()
        dt_ms = time.ticks_diff(now, last_tick)

        if dt_ms < LOOP_MS:
            time.sleep_ms(1)
            continue

        last_tick = now
        dt = dt_ms / 1000.0

        # ── Step 1: Capture & process ──────────────────────────────
        frame = cam.capture()
        result = img_proc.process(frame)

        # ── Step 2: FSM decision ───────────────────────────────────
        state, steering, speed = fsm.update(result, dt)

        # ── Step 3: PID correction ─────────────────────────────────
        if state in ("tracking", "formation"):
            correction = pid_ctrl.compute(0.0, result.midline_offset, dt)
            steering += correction

        # ── Step 4: Send to STM32 ──────────────────────────────────
        comm.send_command(state, steering, speed)

        # ── Step 5: Check for STM32 messages ───────────────────────
        msg = comm.receive()
        if msg:
            fsm.handle_stm32_message(msg)

        # ── Step 6: Optional debug overlay ──────────────────────────
        if result.debug_image:
            # Draw midline and ROI on frame
            pass

if __name__ == "__main__":
    main()
