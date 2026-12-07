"""EtherCAT (CoE / CiA 402) driver for the E-RME linear motor servo drive.

The drive runs in Free Run mode, so Profile Position (PP) and Homing (HM)
are used. No distributed clock synchronization is required.
"""

import logging
import struct
import threading
import time
from collections.abc import Callable
from dataclasses import dataclass

import pysoem

CYCLE_TIME_S = 0.002
SETPOINT_SETTLE_CYCLES = 5
STATE_TIMEOUT_US = 2_000_000
DEFAULT_TIMEOUT_S = 5.0
POLL_INTERVAL_S = 0.005

IDX_ERROR_CODE = 0x603F
IDX_CONTROLWORD = 0x6040
IDX_STATUSWORD = 0x6041
IDX_MODE = 0x6060
IDX_MODE_DISPLAY = 0x6061
IDX_POSITION_ACTUAL = 0x6064
IDX_VELOCITY_ACTUAL = 0x606C
IDX_FOLLOWING_ERROR_WINDOW = 0x6065
IDX_POSITION_WINDOW = 0x6067
IDX_TARGET_POSITION = 0x607A
IDX_HOME_OFFSET = 0x607C
IDX_SOFTWARE_LIMIT = 0x607D
IDX_DIGITAL_INPUTS = 0x60FD
IDX_PROFILE_VELOCITY = 0x6081
IDX_PROFILE_ACCEL = 0x6083
IDX_PROFILE_DECEL = 0x6084
IDX_HOMING_METHOD = 0x6098
IDX_HOMING_SPEEDS = 0x6099
IDX_HOMING_ACCEL = 0x609A
IDX_ENCODER_RESOLUTION = 0x608F
IDX_GEAR_RATIO = 0x6091
IDX_FEED_CONSTANT = 0x6092
IDX_RXPDO1_MAP = 0x1600
IDX_TXPDO1_MAP = 0x1A00
IDX_RXPDO_ASSIGN = 0x1C12
IDX_TXPDO_ASSIGN = 0x1C13

MODE_PROFILE_POSITION = 1
MODE_HOMING = 6
HOMING_METHODS_WITHOUT_MOTION = (35, 37)
HOMING_START_TIMEOUT_S = 1.0
# Actual velocity (user units/s) below which a halted axis counts as stopped.
STOP_VELOCITY_THRESHOLD = 100

INT32_SIZE = 4
INT32_MIN = -(2**31)
INT32_MAX = 2**31 - 1
# 607Dh:02 resets to INT32_MAX at power-on; this value marks "homed".
LIMIT_HOMED_MARKER = INT32_MAX - 1

CW_SHUTDOWN = 0x0006
CW_SWITCH_ON = 0x0007
CW_ENABLE_OPERATION = 0x000F
CW_DISABLE_VOLTAGE = 0x0000
CW_FAULT_RESET = 0x0080
CW_BIT_NEW_SETPOINT = 1 << 4
CW_BIT_CHANGE_IMMEDIATELY = 1 << 5
CW_BIT_HALT = 1 << 8

SW_STATE_MASK = 0x006F
SW_FAULT_MASK = 0x004F
SW_SWITCH_ON_DISABLED = 0x0040
SW_READY_TO_SWITCH_ON = 0x0021
SW_SWITCHED_ON = 0x0023
SW_OPERATION_ENABLED = 0x0027
SW_FAULT = 0x0008
SW_BIT_TARGET_REACHED = 1 << 10
SW_BIT_SETPOINT_ACK = 1 << 12
SW_BIT_HOMING_ATTAINED = 1 << 12
SW_BIT_FOLLOWING_ERROR = 1 << 13
SW_BIT_HOMING_ERROR = 1 << 13

DI_BIT_NEGATIVE_LIMIT = 1 << 0
DI_BIT_POSITIVE_LIMIT = 1 << 1
DI_BIT_HOME_SWITCH = 1 << 2
DI_TRACE_MASK = (
    DI_BIT_NEGATIVE_LIMIT | DI_BIT_POSITIVE_LIMIT | DI_BIT_HOME_SWITCH
)

logger = logging.getLogger(__name__)

# RxPDO layout: controlword (u16), target position (i32), mode (i8)
RXPDO_ENTRIES = (
    (IDX_CONTROLWORD, 0, 16),
    (IDX_TARGET_POSITION, 0, 32),
    (IDX_MODE, 0, 8),
)
RXPDO_FORMAT = "<HiB"

# TxPDO layout: error code, statusword, mode display, position, velocity,
# digital inputs
TXPDO_ENTRIES = (
    (IDX_ERROR_CODE, 0, 16),
    (IDX_STATUSWORD, 0, 16),
    (IDX_MODE_DISPLAY, 0, 8),
    (IDX_POSITION_ACTUAL, 0, 32),
    (IDX_VELOCITY_ACTUAL, 0, 32),
    (IDX_DIGITAL_INPUTS, 0, 32),
)
TXPDO_FORMAT = "<HHbiiI"


class DriveError(RuntimeError):
    """Raised when the drive reports a fault or an operation fails."""


@dataclass
class DriveStatus:
    """Snapshot of the cyclic input data.

    Attributes:
        error_code: Last error code (603Fh).
        statusword: CiA 402 statusword (6041h).
        mode: Active operation mode (6061h).
        position: Actual position in user units (6064h).
        velocity: Actual velocity in user units/s (606Ch).
        digital_inputs: Digital input bits (60FDh).
    """

    error_code: int = 0
    statusword: int = 0
    mode: int = 0
    position: int = 0
    velocity: int = 0
    digital_inputs: int = 0

    @property
    def negative_limit(self) -> bool:
        """Whether the reverse limit switch (NOT) is active."""
        return bool(self.digital_inputs & DI_BIT_NEGATIVE_LIMIT)

    @property
    def positive_limit(self) -> bool:
        """Whether the forward limit switch (POT) is active."""
        return bool(self.digital_inputs & DI_BIT_POSITIVE_LIMIT)

    @property
    def home_switch(self) -> bool:
        """Whether the home switch is active."""
        return bool(self.digital_inputs & DI_BIT_HOME_SWITCH)

    @property
    def is_fault(self) -> bool:
        """Whether the drive is in the Fault state."""
        return (self.statusword & SW_FAULT_MASK) == SW_FAULT

    @property
    def is_enabled(self) -> bool:
        """Whether the drive is in the Operation Enabled state."""
        return (self.statusword & SW_STATE_MASK) == SW_OPERATION_ENABLED


def list_adapters() -> list[tuple[str, str]]:
    """Lists the network adapters usable as an EtherCAT master port.

    Returns:
        A list of ``(name, description)`` tuples.
    """
    return [(a.name, a.desc) for a in pysoem.find_adapters()]


def _pack_map_entry(index: int, subindex: int, bits: int) -> int:
    return (index << 16) | (subindex << 8) | bits


class ERMEDrive:
    """Single-axis E-RME drive controlled over EtherCAT.

    Args:
        ifname: Network adapter name (see :func:`list_adapters`).
        slave_position: Position of the drive on the EtherCAT bus.

    The drive's software limit (607Dh) is kept at the full range. Its upper
    value doubles as a "homed" marker: it is not saved by the drive, so it
    returns to the default after a power cycle, which also loses the home
    position of the incremental encoder.
    """

    def __init__(self, ifname: str, slave_position: int = 0) -> None:
        self._ifname = ifname
        self._slave_position = slave_position
        self._homed = False
        self._marker_homed = False
        self._master = pysoem.Master()
        self._slave: pysoem.CdefSlave | None = None
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._controlword = CW_DISABLE_VOLTAGE
        self._target_position = 0
        self._mode = MODE_PROFILE_POSITION
        self._status = DriveStatus()
        self._halt = False
        self._cancel = threading.Event()

    def __enter__(self) -> "ERMEDrive":
        self.connect()
        return self

    def __exit__(self, *_exc: object) -> None:
        self.close()

    @property
    def status(self) -> DriveStatus:
        """The latest cyclic input data."""
        with self._lock:
            return DriveStatus(**vars(self._status))

    @property
    def is_homed(self) -> bool:
        """Whether homing succeeded since the drive was last powered on."""
        return self._homed

    @property
    def target_position(self) -> int:
        """The position target currently sent to the drive (user units)."""
        with self._lock:
            return self._target_position

    def connect(self) -> None:
        """Opens the adapter, maps PDOs and brings the bus to OP state.

        Raises:
            DriveError: If no slave is found or a state transition fails.
        """
        self._master.open(self._ifname)
        slave_count = self._master.config_init()
        if slave_count <= self._slave_position:
            self._master.close()
            raise DriveError(
                f"No slave at position {self._slave_position} "
                f"(found {slave_count})"
            )
        self._slave = self._master.slaves[self._slave_position]
        self._slave.config_func = self._configure_pdo
        self._master.config_map()

        if (
            self._master.state_check(pysoem.SAFEOP_STATE, STATE_TIMEOUT_US)
            != pysoem.SAFEOP_STATE
        ):
            self._raise_state_error("SAFE_OP")

        self._mode = self._slave.sdo_read(IDX_MODE_DISPLAY, 0, 1)[0]
        self._target_position = self._read_i32(IDX_POSITION_ACTUAL)
        self._write_outputs()
        self._master.send_processdata()
        self._master.receive_processdata(STATE_TIMEOUT_US)

        self._stop_event.clear()
        self._thread = threading.Thread(target=self._cycle, daemon=True)
        self._thread.start()

        self._master.state = pysoem.OP_STATE
        self._master.write_state()
        if (
            self._master.state_check(pysoem.OP_STATE, STATE_TIMEOUT_US)
            != pysoem.OP_STATE
        ):
            self.close()
            self._raise_state_error("OP")

    def close(self) -> None:
        """Disables the drive, stops cyclic exchange and closes the port."""
        if self._thread is not None:
            with self._lock:
                self._controlword = CW_DISABLE_VOLTAGE
            try:
                self._wait_servo_off()
                self._sync_homed_marker()
            except (DriveError, pysoem.SdoError) as exc:
                logger.warning("Could not store the homed marker: %s", exc)
            self._stop_event.set()
            self._thread.join()
            self._thread = None
            self._master.state = pysoem.INIT_STATE
            self._master.write_state()
        self._master.close()

    def enable(self, timeout: float = DEFAULT_TIMEOUT_S) -> None:
        """Runs the CiA 402 state machine up to Operation Enabled.

        Args:
            timeout: Maximum time to wait for each transition, in seconds.

        Raises:
            DriveError: If the drive does not reach Operation Enabled.
        """
        if self.status.is_fault:
            self.fault_reset(timeout)
        sequence = (
            (CW_SHUTDOWN, SW_READY_TO_SWITCH_ON),
            (CW_SWITCH_ON, SW_SWITCHED_ON),
            (CW_ENABLE_OPERATION, SW_OPERATION_ENABLED),
        )
        with self._lock:
            self._target_position = self._status.position
        for controlword, expected in sequence:
            self._set_controlword(controlword)
            self._wait(
                lambda s, e=expected: (s.statusword & SW_STATE_MASK) == e,
                timeout,
                f"state 0x{expected:04X}",
            )

    def disable(self) -> None:
        """Turns the servo off (Disable Voltage) and stores the homed marker.

        Raises:
            DriveError: If the servo does not turn off.
        """
        self._set_controlword(CW_DISABLE_VOLTAGE)
        self._wait_servo_off()
        self._sync_homed_marker()

    def invalidate_home(self) -> None:
        """Marks the home position as lost. Call it before enabling to home.

        Raises:
            DriveError: If the servo is enabled.
        """
        if self.status.is_enabled:
            raise DriveError("Turn the servo off before invalidating home")
        self._homed = False
        self._sync_homed_marker()

    def fault_reset(self, timeout: float = DEFAULT_TIMEOUT_S) -> None:
        """Clears a drive fault with a rising edge on controlword bit 7.

        Args:
            timeout: Maximum time to wait for the fault to clear, in seconds.

        Raises:
            DriveError: If the fault does not clear.
        """
        self._set_controlword(CW_DISABLE_VOLTAGE)
        time.sleep(CYCLE_TIME_S * 5)
        self._set_controlword(CW_FAULT_RESET)
        self._wait(lambda s: not s.is_fault, timeout, "fault reset")
        self._set_controlword(CW_DISABLE_VOLTAGE)

    def set_profile(
        self, velocity: int, acceleration: int, deceleration: int
    ) -> None:
        """Sets the profile velocity, acceleration and deceleration.

        Args:
            velocity: Profile velocity in user units/s (6081h).
            acceleration: Profile acceleration in user units/s^2 (6083h).
            deceleration: Profile deceleration in user units/s^2 (6084h).
        """
        self._write_u32(IDX_PROFILE_VELOCITY, velocity)
        self._write_u32(IDX_PROFILE_ACCEL, acceleration)
        self._write_u32(IDX_PROFILE_DECEL, deceleration)

    def move_to(
        self,
        position: int,
        wait: bool = True,
        timeout: float = 30.0,
    ) -> None:
        """Moves to an absolute position in Profile Position mode.

        Args:
            position: Absolute target position in user units.
            wait: Block until the target is reached.
            timeout: Maximum time to wait for the move, in seconds.

        Raises:
            DriveError: If the drive is not enabled or the move fails.
        """
        self._require_enabled()
        self._cancel.clear()
        self._set_mode(MODE_PROFILE_POSITION)
        self._send_setpoint(position, cancellable=True)
        if wait:
            self.wait_target_reached(position, timeout)

    def _send_setpoint(
        self, position: int, cancellable: bool, wait_idle: bool = True
    ) -> None:
        base = CW_ENABLE_OPERATION | CW_BIT_CHANGE_IMMEDIATELY
        self._set_controlword(base)
        self._wait(
            lambda s: not s.statusword & SW_BIT_SETPOINT_ACK,
            DEFAULT_TIMEOUT_S,
            "set-point acknowledge cleared",
            cancellable=cancellable,
        )
        # Precaution: early moves sometimes did nothing until this wait was
        # added. The cause was not reproduced later; set-points sent during
        # motion are accepted (verified), so stop() skips it.
        if wait_idle:
            self._wait(
                lambda s: bool(s.statusword & SW_BIT_TARGET_REACHED),
                DEFAULT_TIMEOUT_S,
                "drive idle before new set-point",
                cancellable=cancellable,
            )
        # Precaution: put the target on the bus before the bit 4 edge.
        with self._lock:
            self._target_position = position
        time.sleep(CYCLE_TIME_S * SETPOINT_SETTLE_CYCLES)
        self._set_controlword(base | CW_BIT_NEW_SETPOINT)
        self._wait(
            lambda s: bool(s.statusword & SW_BIT_SETPOINT_ACK),
            DEFAULT_TIMEOUT_S,
            "set-point acknowledge",
            cancellable=cancellable,
        )
        self._set_controlword(base)

    def wait_target_reached(self, target: int, timeout: float = 30.0) -> None:
        """Blocks until the drive reports target reached at ``target``.

        Args:
            target: Expected absolute position in user units.
            timeout: Maximum time to wait, in seconds.

        Raises:
            DriveError: On timeout, fault or following error.
        """
        window = self._read_u32(IDX_POSITION_WINDOW)

        def reached(s: DriveStatus) -> bool:
            if s.statusword & SW_BIT_FOLLOWING_ERROR:
                raise DriveError("Following error")
            in_window = abs(s.position - target) <= window
            return in_window and bool(s.statusword & SW_BIT_TARGET_REACHED)

        self._wait(
            reached, timeout, f"target {target} reached", cancellable=True
        )

    def stop(self, timeout: float = DEFAULT_TIMEOUT_S) -> None:
        """Decelerates to a stop and holds the stopped position.

        Any move or homing waiting in another thread fails with
        :class:`DriveError`. In Profile Position mode the stopping point
        (current position plus the braking distance at the profile
        deceleration) is sent as a change-immediately set-point, which the
        drive accepts during motion. Halt (controlword bit 8) is not used
        there because the drive does not acknowledge set-points while
        halted. In other modes (homing) Halt stops the axis, the mode is
        switched to Profile Position and Halt is released.

        Args:
            timeout: Maximum time to wait for the axis to stop, in seconds.

        Raises:
            DriveError: If the drive is not enabled or does not stop.
        """
        self._require_enabled()
        self._cancel.set()
        if self.status.mode == MODE_PROFILE_POSITION:
            status = self.status
            decel = max(self._read_u32(IDX_PROFILE_DECEL), 1)
            braking = status.velocity * abs(status.velocity) // (2 * decel)
            self._send_setpoint(
                status.position + braking, cancellable=False, wait_idle=False
            )
            self._wait_stopped(timeout)
            return
        with self._lock:
            self._halt = True
        try:
            self._wait_stopped(timeout)
            self._set_mode(MODE_PROFILE_POSITION)
        finally:
            with self._lock:
                self._halt = False
        self._send_setpoint(self.status.position, cancellable=False)

    def _wait_stopped(self, timeout: float) -> None:
        self._wait(
            lambda s: abs(s.velocity) <= STOP_VELOCITY_THRESHOLD,
            timeout,
            "axis to stop",
        )

    def home(
        self,
        method: int,
        fast_speed: int,
        slow_speed: int,
        acceleration: int,
        offset: int = 0,
        timeout: float = 60.0,
    ) -> None:
        """Runs a homing procedure (HM mode).

        Args:
            method: CiA 402 homing method (6098h). 35/37 sets the current
                position as home without moving.
            fast_speed: Speed while searching for the switch (6099h:01).
            slow_speed: Speed while searching for zero (6099h:02).
            acceleration: Homing acceleration (609Ah).
            offset: Home offset (607Ch).
            timeout: Maximum time to wait, in seconds.

        Raises:
            DriveError: If the drive is not enabled or homing fails.
        """
        self._require_enabled()
        self._cancel.clear()
        slave = self._require_slave()
        self._homed = False
        slave.sdo_write(IDX_HOMING_METHOD, 0, struct.pack("<b", method))
        self._write_u32(IDX_HOMING_SPEEDS, fast_speed, subindex=1)
        self._write_u32(IDX_HOMING_SPEEDS, slow_speed, subindex=2)
        self._write_u32(IDX_HOMING_ACCEL, acceleration)
        slave.sdo_write(IDX_HOME_OFFSET, 0, struct.pack("<i", offset))
        self._set_mode(MODE_HOMING)
        self._set_controlword(CW_ENABLE_OPERATION)
        self._set_controlword(CW_ENABLE_OPERATION | CW_BIT_NEW_SETPOINT)

        if method not in HOMING_METHODS_WITHOUT_MOTION:
            mask = SW_BIT_HOMING_ATTAINED | SW_BIT_TARGET_REACHED
            try:
                self._wait(
                    lambda s: (s.statusword & mask) != mask,
                    HOMING_START_TIMEOUT_S,
                    "homing to start",
                    cancellable=True,
                )
            except DriveError:
                self._set_controlword(CW_ENABLE_OPERATION)
                raise

        def homed(s: DriveStatus) -> bool:
            if s.statusword & SW_BIT_HOMING_ERROR:
                raise DriveError("Homing error")
            mask = SW_BIT_HOMING_ATTAINED | SW_BIT_TARGET_REACHED
            return (s.statusword & mask) == mask

        try:
            self._wait(homed, timeout, "homing attained", cancellable=True)
        finally:
            self._set_controlword(CW_ENABLE_OPERATION)
        # Stored in the drive when the servo turns off (disable/close).
        self._homed = True
        with self._lock:
            self._target_position = self._status.position
        self._set_mode(MODE_PROFILE_POSITION)

    def set_position_window(self, window: int) -> None:
        """Sets the target-reached position window (6067h).

        Args:
            window: Window in user units.
        """
        self._write_u32(IDX_POSITION_WINDOW, window)

    def set_following_error_window(self, window: int) -> None:
        """Sets the following error window (6065h).

        Args:
            window: Window in user units.
        """
        self._write_u32(IDX_FOLLOWING_ERROR_WINDOW, window)

    def read_unit_config(self) -> dict[str, int]:
        """Reads the encoder resolution, gear ratio and feed constant.

        Returns:
            A dict with the raw values of 608Fh, 6091h and 6092h.
        """
        return {
            "encoder_resolution": self._read_u32(IDX_ENCODER_RESOLUTION, 1),
            "motor_revolutions": self._read_u32(IDX_ENCODER_RESOLUTION, 2),
            "gear_numerator": self._read_u32(IDX_GEAR_RATIO, 1),
            "gear_denominator": self._read_u32(IDX_GEAR_RATIO, 2),
            "feed_constant": self._read_u32(IDX_FEED_CONSTANT, 1),
        }

    def _configure_pdo(self, slave_index: int) -> None:
        slave = self._master.slaves[slave_index]
        self._write_pdo_map(slave, IDX_RXPDO1_MAP, RXPDO_ENTRIES)
        self._write_pdo_map(slave, IDX_TXPDO1_MAP, TXPDO_ENTRIES)
        self._write_pdo_assign(slave, IDX_RXPDO_ASSIGN, IDX_RXPDO1_MAP)
        self._write_pdo_assign(slave, IDX_TXPDO_ASSIGN, IDX_TXPDO1_MAP)
        upper = struct.unpack(
            "<i", slave.sdo_read(IDX_SOFTWARE_LIMIT, 2)[:INT32_SIZE]
        )[0]
        slave.sdo_write(IDX_SOFTWARE_LIMIT, 1, struct.pack("<i", INT32_MIN))
        self._homed = upper == LIMIT_HOMED_MARKER
        self._write_homed_marker(slave, self._homed)

    def _write_homed_marker(self, slave: pysoem.CdefSlave, homed: bool) -> None:
        # The drive rejects 607Dh writes while the servo is enabled.
        upper = LIMIT_HOMED_MARKER if homed else INT32_MAX
        slave.sdo_write(IDX_SOFTWARE_LIMIT, 2, struct.pack("<i", upper))
        self._marker_homed = homed

    def _sync_homed_marker(self) -> None:
        if self._homed != self._marker_homed:
            self._write_homed_marker(self._require_slave(), self._homed)

    def _wait_servo_off(self, timeout: float = DEFAULT_TIMEOUT_S) -> None:
        self._wait(
            lambda s: not s.is_enabled or s.is_fault,
            timeout,
            "servo off",
            allow_fault=True,
        )

    @staticmethod
    def _write_pdo_map(
        slave: pysoem.CdefSlave,
        map_index: int,
        entries: tuple[tuple[int, int, int], ...],
    ) -> None:
        slave.sdo_write(map_index, 0, struct.pack("<B", 0))
        for sub, (index, subindex, bits) in enumerate(entries, start=1):
            entry = _pack_map_entry(index, subindex, bits)
            slave.sdo_write(map_index, sub, struct.pack("<I", entry))
        slave.sdo_write(map_index, 0, struct.pack("<B", len(entries)))

    @staticmethod
    def _write_pdo_assign(
        slave: pysoem.CdefSlave, assign_index: int, map_index: int
    ) -> None:
        slave.sdo_write(assign_index, 0, struct.pack("<B", 0))
        slave.sdo_write(assign_index, 1, struct.pack("<H", map_index))
        slave.sdo_write(assign_index, 0, struct.pack("<B", 1))

    def _cycle(self) -> None:
        slave = self._require_slave()
        next_time = time.perf_counter()
        last_trace: tuple[int, ...] = ()
        while not self._stop_event.is_set():
            self._write_outputs()
            self._master.send_processdata()
            self._master.receive_processdata(int(CYCLE_TIME_S * 1e6))
            raw = bytes(slave.input)
            if len(raw) >= struct.calcsize(TXPDO_FORMAT):
                status = DriveStatus(*struct.unpack_from(TXPDO_FORMAT, raw))
                with self._lock:
                    self._status = status
                    controlword = self._controlword
                    mode = self._mode
                trace = (
                    controlword,
                    mode,
                    status.statusword,
                    status.mode,
                    status.digital_inputs & DI_TRACE_MASK,
                )
                if trace != last_trace:
                    last_trace = trace
                    logger.debug(
                        "cw=0x%04X mode=%d -> sw=0x%04X mode=%d di=0x%X pos=%d",
                        *trace,
                        status.position,
                    )
            next_time += CYCLE_TIME_S
            delay = next_time - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                next_time = time.perf_counter()

    def _write_outputs(self) -> None:
        slave = self._require_slave()
        with self._lock:
            controlword = self._controlword
            if self._halt:
                controlword |= CW_BIT_HALT
            data = struct.pack(
                RXPDO_FORMAT,
                controlword,
                self._target_position,
                self._mode,
            )
        slave.output = data

    def _set_controlword(self, value: int) -> None:
        with self._lock:
            self._controlword = value
        time.sleep(CYCLE_TIME_S * 3)

    def _set_mode(self, mode: int, timeout: float = DEFAULT_TIMEOUT_S) -> None:
        with self._lock:
            self._mode = mode
        self._wait(lambda s: s.mode == mode, timeout, f"mode {mode}")

    def _wait(
        self,
        condition: Callable[[DriveStatus], bool],
        timeout: float,
        what: str,
        allow_fault: bool = False,
        cancellable: bool = False,
    ) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if cancellable and self._cancel.is_set():
                raise DriveError(f"Stopped while waiting for {what}")
            status = self.status
            if status.is_fault and not allow_fault:
                raise DriveError(
                    f"Drive fault while waiting for {what} "
                    f"(error 0x{status.error_code:04X})"
                )
            if condition(status):
                return
            time.sleep(POLL_INTERVAL_S)
        raise DriveError(
            f"Timeout waiting for {what} "
            f"(statusword 0x{self.status.statusword:04X})"
        )

    def _require_slave(self) -> pysoem.CdefSlave:
        if self._slave is None:
            raise DriveError("Not connected")
        return self._slave

    def _require_enabled(self) -> None:
        if not self.status.is_enabled:
            raise DriveError("Drive is not enabled; call enable() first")

    def _read_i32(self, index: int, subindex: int = 0) -> int:
        data = self._require_slave().sdo_read(index, subindex, 4)
        return struct.unpack("<i", data)[0]

    def _read_u32(self, index: int, subindex: int = 0) -> int:
        data = self._require_slave().sdo_read(index, subindex, 4)
        return struct.unpack("<I", data)[0]

    def _write_u32(self, index: int, value: int, subindex: int = 0) -> None:
        self._require_slave().sdo_write(
            index, subindex, struct.pack("<I", value)
        )

    def _raise_state_error(self, target: str) -> None:
        self._master.read_state()
        slave = self._require_slave()
        raise DriveError(
            f"Failed to reach {target}: state=0x{slave.state:02X}, "
            f"AL status=0x{slave.al_status:04X} "
            f"({pysoem.al_status_code_to_string(slave.al_status)})"
        )
