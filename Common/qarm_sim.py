# !/usr/bin/env python3
# coding: utf-8

"""Software stand-in for the QArm hardware so the P1 code can be tested on a
    laptop (macOS/Windows) with no arm attached.

    unified_qarm_lib.py imports this module instead of `quanser.hardware` and
    `gpiozero` when those aren't available (or when QARM_SIM=1 is set). It
    provides drop-in fakes for:

        HIL, HILError, PWMMode, MAX_STRING_LENGTH   (quanser.hardware)
        Motor, RotaryEncoder                        (gpiozero)

    Everything above the hardware layer is the real course code: the joint
    limits, the reach mesh check, the inverse/forward kinematics and the
    current/stuck protections all run exactly as they would on the arm. Only
    the card reads/writes and the gripper motor are faked.

    The fake arm moves instantly to whatever joint angles are written and
    prints each move, so you can follow what the arm would do.

Environment variables:
    QARM_SIM=1            Force the simulator even if quanser is installed.
    QARM_SIM_REALTIME=1   Sleep for roughly as long as the real arm would take
                          to make each move (profile velocity 90 deg/s).
    QARM_SIM_QUIET=1      Don't print each move.
"""

import os
from math import degrees
from time import sleep, time

import numpy as np


def _env_flag(name: str) -> bool:
    return os.environ.get(name, "").strip().lower() in ("1", "true", "yes", "on")


REALTIME = _env_flag("QARM_SIM_REALTIME")
QUIET = _env_flag("QARM_SIM_QUIET")

MAX_STRING_LENGTH = 2048
JOINT_VELOCITY = 1.5708  # rad/s, same profile velocity the real lib configures

_JOINT_CHANNELS = (1000, 1001, 1002, 1003, 1004)  # base, shoulder, elbow, wrist, gripper
_LED_CHANNELS = (11005, 11006, 11007)  # R, G, B
_LED_NAMES = {
    (1, 0, 0): "red (starting / disconnected)",
    (0, 1, 0): "green (connected, OK)",
    (0, 0, 1): "blue (ERROR - check the message above)",
}


def _log(message: str) -> None:
    if not QUIET:
        print(f"[QArm SIM] {message}")


class HILError(Exception):
    """Same interface as quanser.hardware.HILError."""

    def get_error_message(self) -> str:
        return str(self)


class PWMMode:
    """Placeholder for quanser.hardware.PWMMode (unused by the course lib)."""

    DUTY_CYCLE = 0


class HIL:
    """Fake HIL card. Stores the commanded joint angles and reports them back
    as the measured positions, with zero current, speed and PWM."""

    def __init__(self) -> None:
        self._open = False
        self._joints = np.zeros(5, dtype=np.float64)  # b, s, e, w, gripper
        self._joints[4] = 0.1
        self._led = (1, 0, 0)

    # ----- card management -----
    def open(self, card_type: str, card_identifier: str) -> None:
        self._open = True
        print("=" * 60)
        print(" QArm SIMULATOR active - no hardware is connected or moved.")
        print(" Moves are printed as [QArm SIM] lines. Set QARM_SIM_QUIET=1")
        print(" to hide them, or QARM_SIM_REALTIME=1 for real-arm timing.")
        print("=" * 60)

    def is_valid(self) -> bool:
        return self._open

    def set_card_specific_options(self, options: str, max_length: int) -> None:
        pass

    def close(self) -> None:
        self._open = False
        _log("card closed")

    # ----- I/O -----
    def write(
        self,
        analog_channels,
        num_analog_channels,
        pwm_channels,
        num_pwm_channels,
        digital_channels,
        num_digital_channels,
        other_channels,
        num_other_channels,
        analog_buffer,
        pwm_buffer,
        digital_buffer,
        other_buffer,
    ) -> None:
        if not self._open:
            raise HILError("QArm SIM: card is not open.")
        if other_channels is None or num_other_channels == 0:
            return

        new_joints = np.copy(self._joints)
        led = list(self._led)
        joints_written = False
        led_written = False

        for i in range(int(num_other_channels)):
            channel = int(other_channels[i])
            value = float(other_buffer[i])
            if channel in _JOINT_CHANNELS:
                new_joints[_JOINT_CHANNELS.index(channel)] = value
                joints_written = True
            elif channel in _LED_CHANNELS:
                led[_LED_CHANNELS.index(channel)] = value
                led_written = True

        if joints_written:
            self._move_to(new_joints)
        if led_written:
            self._set_led(tuple(led))

    def read(
        self,
        analog_channels,
        num_analog_channels,
        pwm_channels,
        num_pwm_channels,
        digital_channels,
        num_digital_channels,
        other_channels,
        num_other_channels,
        analog_buffer,
        pwm_buffer,
        digital_buffer,
        other_buffer,
    ) -> None:
        if not self._open:
            raise HILError("QArm SIM: card is not open.")

        # Analog channels 5-9 are joint currents: report a small idle current.
        if analog_buffer is not None:
            analog_buffer[: int(num_analog_channels)] = 0.05

        if other_buffer is None:
            return

        for i in range(int(num_other_channels)):
            channel = int(other_channels[i])
            if 1000 <= channel <= 1004:  # joint positions
                other_buffer[i] = self._joints[channel - 1000]
            elif 10000 <= channel <= 10004:  # temperatures
                other_buffer[i] = 25.0
            else:  # speeds (3000s), PWM (11000s)
                other_buffer[i] = 0.0

    # ----- helpers -----
    def _move_to(self, new_joints: np.ndarray) -> None:
        delta = np.abs(new_joints[0:4] - self._joints[0:4])
        if REALTIME and np.max(delta) > 0:
            sleep(float(np.max(delta)) / JOINT_VELOCITY)

        moved = np.any(np.abs(new_joints - self._joints) > 1e-9)
        self._joints = new_joints
        if moved:
            b, s, e, w = (degrees(a) for a in new_joints[0:4])
            _log(
                f"joints (deg) base={b:7.2f} shoulder={s:7.2f} "
                f"elbow={e:7.2f} wrist={w:7.2f} | gripper={new_joints[4]:.2f}"
            )

    def _set_led(self, led: tuple) -> None:
        led = tuple(int(round(c)) for c in led)
        if led != self._led:
            self._led = led
            _log(f"LED -> {_LED_NAMES.get(led, str(led))}")


# ---------------------------------------------------------------------------
# gpiozero stand-ins for the student gripper motor (gripper implementation 1)
# ---------------------------------------------------------------------------

ENCODER_RESOLUTION = 1050  # steps per revolution, matches unified_qarm_lib
_STEPS_PER_READ = 5  # encoder steps the fake motor turns between reads
_READ_DELAY = 0.001  # seconds per encoder read (keeps runs short)


class _GripperState:
    direction = 0  # -1 = forward ("cc"), +1 = backward ("c"), 0 = stopped
    steps = 0
    steps_at_start = 0
    time_at_start = 0.0
    net_degrees = 0.0  # + = clockwise, matching rotate_gripper(+angle)


class Motor:
    """Fake gpiozero.Motor. forward() = counter-clockwise, backward() = clockwise,
    matching how unified_qarm_lib uses it."""

    def __init__(self, forward_pin, backward_pin, pwm: bool = True) -> None:
        self.value = 0.0

    def forward(self, speed: float = 1.0) -> None:
        self._run(-1, speed)

    def backward(self, speed: float = 1.0) -> None:
        self._run(+1, speed)

    def _run(self, direction: int, speed: float) -> None:
        if _GripperState.direction != direction:
            _GripperState.direction = direction
            _GripperState.steps_at_start = _GripperState.steps
            _GripperState.time_at_start = time()
        self.value = -direction * speed

    def stop(self) -> None:
        if _GripperState.direction != 0:
            turned = abs(_GripperState.steps - _GripperState.steps_at_start)
            turned_deg = turned * 360 / ENCODER_RESOLUTION
            _GripperState.net_degrees += _GripperState.direction * turned_deg
            word = "counter-clockwise" if _GripperState.direction < 0 else "clockwise"
            if turned == 0:  # move_gripper_motor_time() never reads the encoder
                ran_for = time() - _GripperState.time_at_start
                _log(f"gripper motor ran {word} for {ran_for:.2f} s")
                _GripperState.direction = 0
                self.value = 0.0
                return
            _log(
                f"gripper motor turned {turned_deg:.0f} deg {word} "
                f"(net {_GripperState.net_degrees:+.0f} deg from start)"
            )
        _GripperState.direction = 0
        self.value = 0.0


class RotaryEncoder:
    """Fake gpiozero.RotaryEncoder. Its step count advances while the fake
    motor is running."""

    def __init__(self, a, b, max_steps: int = 0) -> None:
        pass

    @property
    def steps(self) -> int:
        if _GripperState.direction != 0:
            _GripperState.steps += _GripperState.direction * _STEPS_PER_READ
            sleep(_READ_DELAY)
        return _GripperState.steps
