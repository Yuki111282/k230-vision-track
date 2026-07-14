"""
camera.py — Frame capture wrapper for K230 CanMV sensor
"""

import sensor
import image
import time


class Camera:
    """Wrapper around K230 image sensor for consistent frame capture."""

    def __init__(self, sensor_obj, width=320, height=240):
        self.sensor = sensor_obj
        self.width  = width
        self.height = height

    def capture(self) -> image.Image:
        """Capture a single frame. Returns the image object."""
        return self.sensor.snapshot()

    def set_roi(self, x, y, w, h):
        """Set region of interest for the sensor (hardware ROI)."""
        self.sensor.set_windowing((x, y, w, h))

    def reset_roi(self):
        """Reset ROI to full frame."""
        self.sensor.set_windowing((0, 0, self.width, self.height))
