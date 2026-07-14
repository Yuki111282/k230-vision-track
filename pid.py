"""
pid.py — Visual PID controller for line tracking

Simple PI+D implementation with:
  - Anti-windup integral clamping
  - Derivative on measurement (avoids derivative kick on setpoint change)
  - Output limiting
"""

class PID:
    """Proportional-Integral-Derivative controller."""

    def __init__(self, kp=1.0, ki=0.0, kd=0.0,
                 i_limit=200.0, o_limit=400.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.i_limit = i_limit
        self.o_limit = o_limit

        self.integral   = 0.0
        self.prev_error = 0.0
        self.prev_meas  = 0.0

    def compute(self, setpoint, measurement, dt):
        """
        Compute PID output.
        
        Args:
            setpoint:    Desired value (0.0 = line centered)
            measurement: Actual value (from image_proc, -100..100)
            dt:          Time delta in seconds
        
        Returns:
            Correction value (steering offset)
        """
        error = setpoint - measurement

        # Proportional
        p_out = self.kp * error

        # Integral with anti-windup
        self.integral += error * dt
        if self.integral > self.i_limit:
            self.integral = self.i_limit
        elif self.integral < -self.i_limit:
            self.integral = -self.i_limit
        i_out = self.ki * self.integral

        # Derivative on measurement (not error)
        # d(measurement)/dt = change in line position
        d_meas = (self.prev_meas - measurement) / dt if dt > 0 else 0.0
        d_out = self.kd * d_meas

        self.prev_error = error
        self.prev_meas  = measurement

        # Sum and clamp
        output = p_out + i_out + d_out
        if output > self.o_limit:
            output = self.o_limit
        elif output < -self.o_limit:
            output = -self.o_limit

        return output

    def reset(self):
        """Reset integral and history (e.g. after mode switch)."""
        self.integral   = 0.0
        self.prev_error = 0.0
        self.prev_meas  = 0.0
