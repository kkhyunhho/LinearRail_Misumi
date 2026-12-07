"""Millimetre-level control of the linear rail with safety checks.

All positions are in millimetres relative to the home position. The home
switch sits next to the reverse limit switch, so the usable range is
positive from home. A robot arm rides on the rail, so the servo is kept on
to hold position until it is explicitly disabled or the rail is closed.
"""

import threading
from dataclasses import dataclass
from pathlib import Path
from typing import Self

import yaml

from erme_drive import DriveError, ERMEDrive

CONFIG_PATH = Path(__file__).with_name("config.yaml")

# E-RBM12-M-1560: 1 um magnetic encoder, 1 user unit = 1 encoder count
UNITS_PER_MM = 1000
STROKE_MM = 1560.0

# The forward limit switch (POT) was measured at 1540.536 mm from home
# (2026-12-06).
FORWARD_LIMIT_SWITCH_MM = 1540.536
FORWARD_LIMIT_MARGIN_MM = 5.0
SOFT_LIMIT_MIN_MM = 0.0
SOFT_LIMIT_MAX_MM = FORWARD_LIMIT_SWITCH_MM - FORWARD_LIMIT_MARGIN_MM

POSITION_WINDOW_MM = 0.02
FOLLOWING_ERROR_MM = 10.0

# Safety cap for every speed (catalog maximum is 2000 mm/s).
MAX_VELOCITY_MM_S = 100.0
DEFAULT_VELOCITY_MM_S = 10.0
DEFAULT_ACCEL_MM_S2 = 100.0
MOVE_TIMEOUT_MARGIN_S = 5.0

HOMING_METHOD_HOME_SWITCH_NEGATIVE = 21
DEFAULT_HOMING_FAST_MM_S = 10.0
DEFAULT_HOMING_SLOW_MM_S = 2.0
HOMING_SLOW_PHASE_S = 30.0


class RailBusyError(DriveError):
    """Raised when a motion is requested while another one is running."""


@dataclass
class RailStatus:
    """Snapshot of the rail state in millimetres.

    Attributes:
        homed: Homing succeeded since the drive was powered on.
        enabled: The servo is on and holding position.
        fault: The drive is in the Fault state.
        moving: A move or homing is in progress.
        error_code: Drive error code (603Fh).
        statusword: CiA 402 statusword (6041h).
        position_mm: Actual position.
        target_mm: Position target sent to the drive.
        position_error_mm: Target minus actual position.
        velocity_mm_s: Actual velocity.
        reverse_limit: Reverse limit switch active.
        forward_limit: Forward limit switch active.
        home_switch: Home switch active.
        last_error: Message of the last failed motion, if any.
    """

    homed: bool
    enabled: bool
    fault: bool
    moving: bool
    error_code: int
    statusword: int
    position_mm: float
    target_mm: float
    position_error_mm: float
    velocity_mm_s: float
    reverse_limit: bool
    forward_limit: bool
    home_switch: bool
    last_error: str | None


def to_units(mm: float) -> int:
    """Converts millimetres to drive user units.

    Args:
        mm: Length in millimetres.

    Returns:
        Length in user units (micrometres).
    """
    return round(mm * UNITS_PER_MM)


def to_mm(units: int) -> float:
    """Converts drive user units to millimetres.

    Args:
        units: Length in user units (micrometres).

    Returns:
        Length in millimetres.
    """
    return units / UNITS_PER_MM


def check_velocity(velocity_mm_s: float) -> float:
    """Validates a speed against the safety cap.

    Args:
        velocity_mm_s: Speed in mm/s.

    Returns:
        The same speed.

    Raises:
        ValueError: If the speed is not in (0, MAX_VELOCITY_MM_S].
    """
    if not 0 < velocity_mm_s <= MAX_VELOCITY_MM_S:
        raise ValueError(
            f"velocity must be in (0, {MAX_VELOCITY_MM_S}] mm/s, "
            f"got {velocity_mm_s}"
        )
    return velocity_mm_s


def load_config() -> dict:
    """Loads ``config.yaml`` next to this module.

    Returns:
        The parsed configuration, or an empty dict if the file is missing.
    """
    try:
        with CONFIG_PATH.open(encoding="utf-8") as f:
            return yaml.safe_load(f) or {}
    except FileNotFoundError:
        return {}


def _move_timeout_s(
    distance_mm: float, velocity_mm_s: float, accel_mm_s2: float
) -> float:
    ramp_s = 2 * velocity_mm_s / accel_mm_s2
    return abs(distance_mm) / velocity_mm_s + ramp_s + MOVE_TIMEOUT_MARGIN_S


class LinearRail:
    """The linear rail axis in millimetres, with range and speed checks.

    Motions are serialized: a second move or homing while one is running
    raises :class:`RailBusyError`. :meth:`stop` and :meth:`status` may be
    called from other threads at any time.

    Args:
        ifname: Network adapter name.
        slave: Position of the drive on the EtherCAT bus.
    """

    def __init__(self, ifname: str, slave: int = 0) -> None:
        self._drive = ERMEDrive(ifname, slave)
        self._motion_lock = threading.Lock()
        self._last_error: str | None = None

    @classmethod
    def from_config(
        cls, ifname: str | None = None, slave: int | None = None
    ) -> Self:
        """Creates a rail using ``config.yaml`` for missing arguments.

        Args:
            ifname: Adapter name, or None to use ``ethercat.ifname``.
            slave: Bus position, or None to use ``ethercat.slave``.

        Returns:
            A new, unconnected rail.

        Raises:
            DriveError: If no adapter name is given or configured.
        """
        ethercat = load_config().get("ethercat") or {}
        ifname = ifname if ifname is not None else ethercat.get("ifname")
        if not ifname:
            raise DriveError(
                f"Adapter not set: pass --ifname or set ethercat.ifname in "
                f"{CONFIG_PATH.name}"
            )
        slave = slave if slave is not None else int(ethercat.get("slave", 0))
        return cls(ifname, slave)

    def __enter__(self) -> Self:
        self.connect()
        return self

    def __exit__(self, *_exc: object) -> None:
        self.close()

    def connect(self) -> None:
        """Connects to the drive and applies the position windows."""
        self._drive.connect()
        self._drive.set_position_window(to_units(POSITION_WINDOW_MM))
        self._drive.set_following_error_window(to_units(FOLLOWING_ERROR_MM))

    def close(self) -> None:
        """Turns the servo off and disconnects. The rail is free afterwards."""
        self._drive.close()

    def status(self) -> RailStatus:
        """Returns the current rail state."""
        s = self._drive.status
        target = self._drive.target_position
        return RailStatus(
            homed=self._drive.is_homed,
            enabled=s.is_enabled,
            fault=s.is_fault,
            moving=self._motion_lock.locked(),
            error_code=s.error_code,
            statusword=s.statusword,
            position_mm=to_mm(s.position),
            target_mm=to_mm(target),
            position_error_mm=to_mm(target - s.position),
            velocity_mm_s=to_mm(s.velocity),
            reverse_limit=s.negative_limit,
            forward_limit=s.positive_limit,
            home_switch=s.home_switch,
            last_error=self._last_error,
        )

    def enable(self) -> None:
        """Turns the servo on; the current position is held."""
        if not self._drive.status.is_enabled:
            self._drive.enable()

    def disable(self) -> None:
        """Turns the servo off. The rail is free to move afterwards.

        Raises:
            RailBusyError: If a motion is running.
        """
        with self._exclusive("disable"):
            self._drive.disable()

    def reset(self) -> None:
        """Clears a drive fault. The servo is off afterwards."""
        with self._exclusive("reset"):
            self._drive.fault_reset()

    def stop(self) -> None:
        """Decelerates any running motion and holds the stopped position."""
        if self._drive.status.is_enabled:
            self._drive.stop()

    def home(
        self,
        method: int = HOMING_METHOD_HOME_SWITCH_NEGATIVE,
        fast_mm_s: float = DEFAULT_HOMING_FAST_MM_S,
        slow_mm_s: float = DEFAULT_HOMING_SLOW_MM_S,
        accel_mm_s2: float = DEFAULT_ACCEL_MM_S2,
    ) -> None:
        """Runs homing on the home switch and keeps the servo on.

        Args:
            method: CiA 402 homing method.
            fast_mm_s: Speed while searching for the switch.
            slow_mm_s: Speed while searching for the switch edge.
            accel_mm_s2: Homing acceleration.

        Raises:
            RailBusyError: If a motion is running.
            ValueError: If a speed or the acceleration is out of range.
            DriveError: If homing fails or is stopped.
        """
        check_velocity(fast_mm_s)
        check_velocity(slow_mm_s)
        _check_accel(accel_mm_s2)
        with self._exclusive("home"):
            if not self._drive.status.is_enabled:
                self._drive.invalidate_home()
                self._drive.enable()
            # Worst case: the whole stroke at the fast speed, then the edge
            # search at the slow speed.
            timeout = (
                _move_timeout_s(STROKE_MM, fast_mm_s, accel_mm_s2)
                + HOMING_SLOW_PHASE_S
            )
            self._drive.home(
                method,
                to_units(fast_mm_s),
                to_units(slow_mm_s),
                to_units(accel_mm_s2),
                timeout=timeout,
            )

    def move(
        self,
        position_mm: float,
        velocity_mm_s: float = DEFAULT_VELOCITY_MM_S,
        accel_mm_s2: float = DEFAULT_ACCEL_MM_S2,
        relative: bool = False,
        check_limits: bool = True,
    ) -> None:
        """Moves to a position, then keeps the servo on to hold it.

        Args:
            position_mm: Target position, or distance if ``relative``.
            velocity_mm_s: Profile velocity.
            accel_mm_s2: Profile acceleration and deceleration.
            relative: Interpret ``position_mm`` relative to the target.
            check_limits: Require homing and the software range. Hardware
                limit switches stay active either way.

        Raises:
            RailBusyError: If a motion is running.
            ValueError: If the target, speed or acceleration is out of
                range.
            DriveError: If not homed, or the move fails or is stopped.
        """
        check_velocity(velocity_mm_s)
        _check_accel(accel_mm_s2)
        with self._exclusive("move"):
            if check_limits and not self._drive.is_homed:
                raise DriveError(
                    "Not homed since the drive was powered on; home first"
                )
            target_mm = position_mm
            if relative:
                status = self._drive.status
                base = (
                    self._drive.target_position
                    if status.is_enabled
                    else status.position
                )
                target_mm += to_mm(base)
            in_range = SOFT_LIMIT_MIN_MM <= target_mm <= SOFT_LIMIT_MAX_MM
            if check_limits and not in_range:
                raise ValueError(
                    f"Target {target_mm:.3f} mm is outside the software "
                    f"limits [{SOFT_LIMIT_MIN_MM}, {SOFT_LIMIT_MAX_MM:.3f}] mm"
                )
            self.enable()
            accel = to_units(accel_mm_s2)
            self._drive.set_profile(to_units(velocity_mm_s), accel, accel)
            distance_mm = target_mm - to_mm(self._drive.status.position)
            timeout = _move_timeout_s(distance_mm, velocity_mm_s, accel_mm_s2)
            self._drive.move_to(to_units(target_mm), timeout=timeout)

    def _exclusive(self, what: str) -> "_MotionGuard":
        return _MotionGuard(self, what)


class _MotionGuard:
    def __init__(self, rail: LinearRail, what: str) -> None:
        self._rail = rail
        self._what = what

    def __enter__(self) -> None:
        if not self._rail._motion_lock.acquire(blocking=False):
            raise RailBusyError(f"Cannot {self._what}: a motion is running")
        self._rail._last_error = None

    def __exit__(
        self, exc_type: type[BaseException] | None, exc: object, _tb: object
    ) -> None:
        if exc is not None:
            self._rail._last_error = str(exc)
        self._rail._motion_lock.release()


def _check_accel(accel_mm_s2: float) -> None:
    if accel_mm_s2 <= 0:
        raise ValueError(f"acceleration must be positive, got {accel_mm_s2}")
