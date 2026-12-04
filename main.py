"""Command line interface for controlling the E-RME linear rail."""

import argparse
import sys

from erme_drive import DriveError, ERMEDrive, list_adapters

DEFAULT_VELOCITY = 10_000
DEFAULT_ACCEL = 100_000
DEFAULT_HOMING_METHOD = 35
DEFAULT_HOMING_FAST = 5_000
DEFAULT_HOMING_SLOW = 1_000


def _cmd_adapters(_args: argparse.Namespace) -> None:
    for name, desc in list_adapters():
        print(f"{name}  |  {desc}")


def _cmd_info(args: argparse.Namespace) -> None:
    with ERMEDrive(args.ifname, args.slave) as drive:
        status = drive.status
        print(f"statusword : 0x{status.statusword:04X}")
        print(f"error code : 0x{status.error_code:04X}")
        print(f"mode       : {status.mode}")
        print(f"position   : {status.position}")
        print(f"velocity   : {status.velocity}")
        for key, value in drive.read_unit_config().items():
            print(f"{key:<19}: {value}")


def _cmd_move(args: argparse.Namespace) -> None:
    with ERMEDrive(args.ifname, args.slave) as drive:
        drive.set_profile(args.velocity, args.accel, args.accel)
        drive.enable()
        drive.move_to(args.position, relative=args.relative)
        print(f"Reached position {drive.status.position}")


def _cmd_home(args: argparse.Namespace) -> None:
    with ERMEDrive(args.ifname, args.slave) as drive:
        drive.enable()
        drive.home(args.method, args.fast, args.slow, args.accel)
        print(f"Homing done, position {drive.status.position}")


def _cmd_reset(args: argparse.Namespace) -> None:
    with ERMEDrive(args.ifname, args.slave) as drive:
        drive.fault_reset()
        print("Fault cleared")


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("adapters", help="list network adapters").set_defaults(
        func=_cmd_adapters
    )

    def add_common(p: argparse.ArgumentParser) -> None:
        p.add_argument("ifname", help="adapter name from 'adapters'")
        p.add_argument("--slave", type=int, default=0, help="bus position")

    info = sub.add_parser("info", help="read drive status and units")
    add_common(info)
    info.set_defaults(func=_cmd_info)

    move = sub.add_parser("move", help="move in Profile Position mode")
    add_common(move)
    move.add_argument("position", type=int, help="target in user units")
    move.add_argument("--relative", action="store_true")
    move.add_argument("--velocity", type=int, default=DEFAULT_VELOCITY)
    move.add_argument("--accel", type=int, default=DEFAULT_ACCEL)
    move.set_defaults(func=_cmd_move)

    home = sub.add_parser("home", help="run homing")
    add_common(home)
    home.add_argument("--method", type=int, default=DEFAULT_HOMING_METHOD)
    home.add_argument("--fast", type=int, default=DEFAULT_HOMING_FAST)
    home.add_argument("--slow", type=int, default=DEFAULT_HOMING_SLOW)
    home.add_argument("--accel", type=int, default=DEFAULT_ACCEL)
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
    try:
        args.func(args)
    except DriveError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
