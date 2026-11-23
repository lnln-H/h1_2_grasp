"""Reference deploy's manual startup/teleop gates, independent of ROS.

Reference: h1_2_real_deploy_20261119/scripts/deploy_h1_2_flat_reaching.py
and its RobotClient remote protocol. No service or motor publication here.
"""
from collections import deque
import math
import struct

import numpy as np

R1, L1, START, L2, A, B, X, Y, UP, DOWN, LEFT = (0, 1, 2, 5, 8, 9, 10, 11, 12, 14, 15)


def mask(*bits):
    return sum(1 << bit for bit in bits)


class OperatorControl:
    def __init__(self, max_yaw=0.3):
        self.max_yaw = max_yaw
        self.phase = 'WAIT_START'
        self.move_enabled = False
        self.grasp_enabled = False
        self.joystick_ready = False
        self.axes = np.zeros(3)
        self.received = -math.inf
        self.previous = 0
        self.events = deque()
        self.stop_pending = False
        self.teach_since = None
        self.teach_held = False
        self.teach_needs_release = False

    def packet(self, data, now):
        """Decode Unitree LowState.wireless_remote; source selected by config."""
        data = bytes(data)
        if len(data) != 40:
            raise ValueError('Expected 40 wireless_remote bytes')
        buttons = struct.unpack_from('<H', data, 2)[0]
        stop = mask(L2, UP, LEFT)
        if buttons & stop == stop or buttons == mask(L1, UP, A):
            self.previous = buttons
            self.stop_pending = True
            self.events.clear()
            self.joystick_ready = False
            self.teach_held = False
            self.teach_since = None
            return
        lx, rx, _ry = struct.unpack_from('<fff', data, 4)
        ly = struct.unpack_from('<f', data, 20)[0]
        axes = np.array([ly, -lx, -rx], dtype=float)
        if not np.isfinite(axes).all():
            self.joystick_ready = False
            raise ValueError('Non-finite joystick axes')
        # A packet gap, not an unmoved stick, invalidates movement enable centring.
        if now - self.received >= 0.5:
            self.joystick_ready = False
            if self.teach_held:
                self.teach_needs_release = True
                self.teach_since = None
        self.axes = np.clip(axes, -1, 1)
        self.received = now
        previous = self.previous
        teach = mask(L2, Y)
        if buttons == teach:
            self.teach_held = True
            if self.teach_since is None and not self.teach_needs_release:
                self.teach_since = now
        else:
            self.teach_held = False
            self.teach_since = None
            self.teach_needs_release = False
        changed = buttons != previous
        self.previous = buttons
        if not changed:
            return
        combos = {
            mask(L2, START): 'START',
            mask(L1, R1, A): 'ENABLE_POLICY',
            mask(A): 'TOGGLE_MOVE',
            mask(X): 'TOGGLE_GRASP',
            mask(Y): 'TOGGLE_CALIBRATION',
            mask(UP): 'CALIBRATION_NEXT',
            mask(DOWN): 'CALIBRATION_PREVIOUS',
            mask(B): 'RESET',
            mask(L1): 'READY_POSITION',
            mask(R1): 'ZERO_POSITION',
        }
        if buttons in combos:
            # Match reference a_pressed/x_pressed. Releasing L1/R1 from the
            # enable-policy chord while A is still held must NOT enable walking.
            if buttons == mask(Y) and previous & mask(L2, Y) == mask(L2, Y):
                return
            if buttons == mask(A) and previous & mask(A):
                return
            if buttons == mask(X) and previous & mask(X):
                return
            self.events.append((combos[buttons], now))

    def reset(self):
        self.phase = 'WAIT_START'
        self.move_enabled = self.grasp_enabled = self.joystick_ready = False
        self.events.clear()
        self.teach_since = None
        self.teach_held = False
        self.teach_needs_release = True

    def enable_policy(self):
        if self.phase not in ('WAIT_POLICY', 'POLICY'):
            return False
        self.phase = 'POLICY'
        self.move_enabled = self.grasp_enabled = self.joystick_ready = False
        return True

    def command(self, now):
        command = np.zeros(3, dtype=np.float32)
        if self.phase != 'POLICY' or not self.move_enabled or now-self.received >= 0.5:
            self.joystick_ready = False
            return command
        if not self.joystick_ready:
            self.joystick_ready = bool(np.max(np.abs(self.axes)) <= 0.05)
            return command
        axes = self.axes.copy()
        axes[np.abs(axes) <= 0.05] = 0
        command[:2] = 0.3 * axes[:2] / max(1., np.linalg.norm(axes[:2]))
        command[2] = self.max_yaw * axes[2]
        return command
