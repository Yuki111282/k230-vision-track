"""
fsm.py — Finite State Machine for vision-based car control

States:
  NORMAL_TRACKING  — line following with visual PID
  T_JUNCTION       — detected T-junction, choose path (default: left)
  CROSSROAD        — detected crossroad, go straight
  ROUNDABOUT       — detected roundabout entry
  OBSTACLE_AVOID   — STM32 reported obstacle, switch to half-screen tracking
  FINISH_STOP      — red block detected, stop

Transitions triggered by image_proc results + STM32 obstacle messages.
"""

import time
from collections import namedtuple

FsmCommand = namedtuple('FsmCommand', ['state', 'steering', 'speed'])

# Timers for debouncing (avoid quick state flicker)
DEBOUNCE_MS = 300


class StateMachine:
    """Manages driving states and transitions based on vision results."""

    STATES = [
        'normal_tracking',
        't_junction',
        'crossroad',
        'roundabout',
        'obstacle_avoid',
        'finish_stop',
    ]

    def __init__(self):
        self.current      = 'normal_tracking'
        self.prev_state   = 'normal_tracking'
        self.enter_time   = time.ticks_ms()
        self.last_junction = 'none'

        # Default speeds per state
        self.speeds = {
            'normal_tracking': 550,
            't_junction':      400,
            'crossroad':       500,
            'roundabout':      350,
            'obstacle_avoid':  350,
            'finish_stop':     0,
        }

        # Default steering: negative = left, positive = right
        self.steer_defaults = {
            't_junction':      -60,    # turn left at T-junction
            'crossroad':        0,     # go straight
            'roundabout':      50,     # veer right into roundabout
            'obstacle_avoid': -40,     # half-screen tracking bias left
        }

    def update(self, proc_result, dt):
        """Evaluate transitions and return FsmCommand."""

        junction = proc_result.junction_type
        red      = proc_result.red_block_detected
        obstacle = proc_result.obstacle_warning
        line_ok  = proc_result.line_detected

        now = time.ticks_ms()
        elapsed = time.ticks_diff(now, self.enter_time)

        # ── Transition logic ────────────────────────────────────────

        # Priority 1: Finish stop (red block)
        if red and self.current != 'finish_stop':
            self._transition('finish_stop')
            return FsmCommand('finish_stop', 0, 0)

        # Priority 2: Obstacle avoidance (STM32 signal)
        if obstacle and self.current != 'obstacle_avoid':
            self._transition('obstacle_avoid')
            return FsmCommand('obstacle_avoid',
                              self.steer_defaults['obstacle_avoid'],
                              self.speeds['obstacle_avoid'])

        # If no line detected → maintain last heading (coast)
        if not line_ok:
            return FsmCommand(self.current, 0, self.speeds.get(self.current, 400))

        # Priority 3: Junction handling (debounced)
        if junction != 'none' and elapsed > DEBOUNCE_MS:
            if junction != self.last_junction:
                self.last_junction = junction
                if junction == 't_junction':
                    self._transition('t_junction')
                elif junction == 'cross':
                    self._transition('crossroad')
                elif junction == 'roundabout':
                    self._transition('roundabout')

        # Return to normal when junction clears
        if junction == 'none' and self.current in ('t_junction', 'crossroad',
                                                    'roundabout', 'obstacle_avoid'):
            self._transition('normal_tracking')

        # ── Build command ───────────────────────────────────────────
        steer = self.steer_defaults.get(self.current, 0)
        speed = self.speeds.get(self.current, 500)

        return FsmCommand(self.current, steer, speed)

    def handle_stm32_message(self, msg):
        """Process incoming UART message from STM32 (e.g. obstacle warning)."""
        if msg.get('type') == 'OA':   # obstacle alert
            self._transition('obstacle_avoid')

    def _transition(self, new_state):
        """Execute a state transition."""
        self.prev_state = self.current
        self.current    = new_state
        self.enter_time = time.ticks_ms()

    def get_state(self):
        return self.current
