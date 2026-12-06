"""Command line interface for controlling the E-RME linear rail.

All positions are in millimetres relative to the home position. The home
switch sits next to the reverse limit switch, so the usable range is
positive from home.
"""

import argparse
import logging
import sys
from collections.abc import Generator
from contextlib import contextmanager
from pathlib import Path

import yaml

from erme_drive import DriveError, ERMEDrive, list_adapters

CONFIG_PATH = Path(__file__).with_name("config.yaml")

# E-RBM12-M-1560: 1 um magnetic encoder, 1 user unit = 1 encoder count
UNITS_PER_MM = 1000

# Move targets are checked on the PC side. The forward limit switch (POT)
# was measured at 1540.536 mm from home (2026-12-06).
FORWARD_LIMIT_SWITCH_MM = 1540.536
FORWARD_LIMIT_MARGIN_MM = 5.0
SOFT_LIMIT_MIN_MM = 0.0
SOFT_LIMIT_MAX_MM = FORWARD_LIMIT_SWITCH_MM - FORWARD_LIMIT_MARGIN_MM

POSITION_WINDOW_MM = 0.02
FOLLOWING_ERROR_MM = 10.0

# Safety cap for every speed option (catalog maximum is 2000 mm/s).
MAX_VELOCITY_MM_S = 100.0
DEFAULT_VELOCITY_MM_S = 10.0
DEFAULT_ACCEL_MM_S2 = 100.0
MOVE_TIMEOUT_MARGIN_S = 5.0

HOMING_METHOD_HOME_SWITCH_NEGATIVE = 21
DEFAULT_HOMING_FAST_MM_S = 10.0
DEFAULT_HOMING_SLOW_MM_S = 2.0
# Home is the home switch edge; park slightly away so the sensor stays off.
DEFAULT_HOME_PARK_MM = 1.0
STROKE_MM = 1560.0
HOMING_SLOW_PHASE_S = 30.0


def _to_units(mm: float) -> int:
    return round(mm * UNITS_PER_MM)


def _to_mm(units: int) -> float:
    return units / UNITS_PER_MM


def _velocity(text: str) -> float:
    value = float(text)
    if not 0 < value <= MAX_VELOCITY_MM_S:
        raise argparse.ArgumentTypeError(
            f"must be in (0, {MAX_VELOCITY_MM_S}] mm/s"
        )
    return value


def _load_ethercat_config() -> tuple[str, int]:
    try:
        with CONFIG_PATH.open(encoding="utf-8") as f:
            config = yaml.safe_load(f) or {}
    except FileNotFoundError as exc:
        raise DriveError(
            f"{CONFIG_PATH.name} not found; pass --ifname or create it"
        ) from exc
    ethercat = config.get("ethercat") or {}
    ifname = ethercat.get("ifname")
    if not ifname:
        raise DriveError(f"ethercat.ifname is missing in {CONFIG_PATH.name}")
    return ifname, int(ethercat.get("slave", 0))


@contextmanager
def _open(args: argparse.Namespace) -> Generator[ERMEDrive]:
    ifname, slave = args.ifname, args.slave
    if ifname is None or slave is None:
        config_ifname, config_slave = _load_ethercat_config()
        ifname = ifname if ifname is not None else config_ifname
        slave = slave if slave is not None else config_slave
    with ERMEDrive(ifname, slave) as drive:
        drive.set_position_window(_to_units(POSITION_WINDOW_MM))
        drive.set_following_error_window(_to_units(FOLLOWING_ERROR_MM))
        yield drive


def _cmd_adapters(_args: argparse.Namespace) -> None:
    for name, desc in list_adapters():
        print(f"{name}  |  {desc}")


def _cmd_info(args: argparse.Namespace) -> None:
    with _open(args) as drive:
        status = drive.status
        print(f"statusword    : 0x{status.statusword:04X}")
        print(f"error code    : 0x{status.error_code:04X}")
        print(f"mode          : {status.mode}")
        print(f"homed         : {'yes' if drive.is_homed else 'NO'}")
        print(f"position      : {_to_mm(status.position):.3f} mm")
        print(f"velocity      : {_to_mm(status.velocity):.3f} mm/s")
        print(f"reverse limit : {'ON' if status.negative_limit else 'off'}")
        print(f"forward limit : {'ON' if status.positive_limit else 'off'}")
        print(f"home switch   : {'ON' if status.home_switch else 'off'}")


def _move_timeout_s(
    distance_mm: float, velocity_mm_s: float, accel_mm_s2: float
) -> float:
    ramp_s = 2 * velocity_mm_s / accel_mm_s2
    return abs(distance_mm) / velocity_mm_s + ramp_s + MOVE_TIMEOUT_MARGIN_S


def _move(
    drive: ERMEDrive,
    target_mm: float,
    velocity_mm_s: float,
    accel_mm_s2: float,
    check_limits: bool = True,
) -> None:
    in_range = SOFT_LIMIT_MIN_MM <= target_mm <= SOFT_LIMIT_MAX_MM
    if check_limits and not in_range:
        raise DriveError(
            f"Target {target_mm:.3f} mm is outside the software limits "
            f"[{SOFT_LIMIT_MIN_MM}, {SOFT_LIMIT_MAX_MM}] mm"
        )
    accel = _to_units(accel_mm_s2)
    drive.set_profile(_to_units(velocity_mm_s), accel, accel)
    distance_mm = target_mm - _to_mm(drive.status.position)
    timeout = _move_timeout_s(distance_mm, velocity_mm_s, accel_mm_s2)
    drive.move_to(_to_units(target_mm), timeout=timeout)


def _cmd_move(args: argparse.Namespace) -> None:
    with _open(args) as drive:
        if not drive.is_homed and not args.no_limit:
            raise DriveError(
                "Not homed since the drive was powered on; run 'home' first "
                "(or pass --no-limit to move without position checks)"
            )
        target_mm = args.position
        if args.relative:
            target_mm += _to_mm(drive.status.position)
        drive.enable()
        _move(
            drive,
            target_mm,
            args.velocity,
            args.accel,
            check_limits=not args.no_limit,
        )
        print(f"Reached {_to_mm(drive.status.position):.3f} mm")


def _cmd_home(args: argparse.Namespace) -> None:
    with _open(args) as drive:
        drive.invalidate_home()
        drive.enable()
        # Worst case: the whole stroke at the fast speed, then the slow search.
        timeout = (
            _move_timeout_s(STROKE_MM, args.fast, args.accel)
            + HOMING_SLOW_PHASE_S
        )
        drive.home(
            args.method,
            _to_units(args.fast),
            _to_units(args.slow),
            _to_units(args.accel),
            timeout=timeout,
        )
        print(f"Homing done at {_to_mm(drive.status.position):.3f} mm")
        if args.park > 0:
            _move(drive, args.park, args.fast, args.accel)
            print(f"Parked at {_to_mm(drive.status.position):.3f} mm")


def _cmd_reset(args: argparse.Namespace) -> None:
    with _open(args) as drive:
        drive.fault_reset()
        print("Fault cleared")


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("adapters", help="list network adapters").set_defaults(
        func=_cmd_adapters
    )

    def add_common(p: argparse.ArgumentParser) -> None:
        p.add_argument(
            "-v", "--verbose", action="store_true", help="trace drive status"
        )
        p.add_argument("--ifname", help="adapter name (default: config.yaml)")
        p.add_argument(
            "--slave", type=int, help="bus position (default: config.yaml)"
        )

    info = sub.add_parser("info", help="read drive status and sensors")
    add_common(info)
    info.set_defaults(func=_cmd_info)

    move = sub.add_parser("move", help="move to a position in mm")
    add_common(move)
    move.add_argument("position", type=float, help="target in mm")
    move.add_argument("--relative", action="store_true")
    move.add_argument(
        "--no-limit",
        action="store_true",
        help="skip the homed and range checks (hardware limits stay active)",
    )
    move.add_argument(
        "--velocity",
        type=_velocity,
        default=DEFAULT_VELOCITY_MM_S,
        help=f"mm/s, max {MAX_VELOCITY_MM_S}",
    )
    move.add_argument(
        "--accel", type=float, default=DEFAULT_ACCEL_MM_S2, help="mm/s^2"
    )
    move.set_defaults(func=_cmd_move)

    home = sub.add_parser("home", help="run homing on the home switch")
    add_common(home)
    home.add_argument(
        "--method", type=int, default=HOMING_METHOD_HOME_SWITCH_NEGATIVE
    )
    home.add_argument(
        "--fast",
        type=_velocity,
        default=DEFAULT_HOMING_FAST_MM_S,
        help=f"mm/s, max {MAX_VELOCITY_MM_S}",
    )
    home.add_argument(
        "--slow",
        type=_velocity,
        default=DEFAULT_HOMING_SLOW_MM_S,
        help=f"mm/s, max {MAX_VELOCITY_MM_S}",
    )
    home.add_argument(
        "--accel", type=float, default=DEFAULT_ACCEL_MM_S2, help="mm/s^2"
    )
    home.add_argument(
        "--park",
        type=float,
        default=DEFAULT_HOME_PARK_MM,
        help="move here after homing in mm (0 to stay at home)",
    )
    home.set_defaults(func=_cmd_home)

    reset = sub.add_parser("reset", help="clear drive fault")
    add_common(reset)
    reset.set_defaults(func=_cmd_reset)
    return parser


def main() -> int:
    """Parses arguments and runs the selected command.

    Returns:
        Process exit code.
    """
    args = _build_parser().parse_args()
    if getattr(args, "verbose", False):
        logging.basicConfig(
            level=logging.DEBUG,
            format="%(relativeCreated)8.0f ms  %(message)s",
        )
    try:
        args.func(args)
    except DriveError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
