"""Command line interface for controlling the E-RME linear rail.

One-shot commands (info, home, move, reset) turn the servo off when they
finish, so the rail is free between commands. Use ``serve`` to keep the
servo on and hold position while other programs send commands over HTTP.
"""

import argparse
import logging
import sys

from erme_drive import DriveError, list_adapters
from rail import (
    DEFAULT_ACCEL_MM_S2,
    DEFAULT_HOMING_FAST_MM_S,
    DEFAULT_HOMING_SLOW_MM_S,
    DEFAULT_VELOCITY_MM_S,
    HOMING_METHOD_HOME_SWITCH_NEGATIVE,
    MAX_VELOCITY_MM_S,
    LinearRail,
    check_velocity,
    load_config,
)
from server import DEFAULT_HOST, DEFAULT_PORT, serve


def _velocity(text: str) -> float:
    try:
        return check_velocity(float(text))
    except ValueError as exc:
        raise argparse.ArgumentTypeError(str(exc)) from exc


def _rail(args: argparse.Namespace) -> LinearRail:
    return LinearRail.from_config(args.ifname, args.slave)


def _cmd_adapters(_args: argparse.Namespace) -> None:
    for name, desc in list_adapters():
        print(f"{name}  |  {desc}")


def _cmd_info(args: argparse.Namespace) -> None:
    with _rail(args) as rail:
        s = rail.status()
        print(f"statusword    : 0x{s.statusword:04X}")
        print(f"error code    : 0x{s.error_code:04X}")
        print(f"homed         : {'yes' if s.homed else 'NO'}")
        print(f"position      : {s.position_mm:.3f} mm")
        print(f"velocity      : {s.velocity_mm_s:.3f} mm/s")
        print(f"reverse limit : {'ON' if s.reverse_limit else 'off'}")
        print(f"forward limit : {'ON' if s.forward_limit else 'off'}")
        print(f"home switch   : {'ON' if s.home_switch else 'off'}")


def _cmd_move(args: argparse.Namespace) -> None:
    with _rail(args) as rail:
        rail.move(
            args.position,
            args.velocity,
            args.accel,
            relative=args.relative,
            check_limits=not args.no_limit,
        )
        print(f"Reached {rail.status().position_mm:.3f} mm")


def _cmd_home(args: argparse.Namespace) -> None:
    with _rail(args) as rail:
        rail.home(args.method, args.fast, args.slow, args.accel)
        print(f"Homing done at {rail.status().position_mm:.3f} mm")


def _cmd_reset(args: argparse.Namespace) -> None:
    with _rail(args) as rail:
        rail.reset()
        print("Fault cleared")


def _cmd_serve(args: argparse.Namespace) -> None:
    server_config = load_config().get("server") or {}
    host = args.host or server_config.get("host", DEFAULT_HOST)
    port = args.port or int(server_config.get("port", DEFAULT_PORT))
    serve(_rail(args), host, port)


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
    home.set_defaults(func=_cmd_home)

    reset = sub.add_parser("reset", help="clear drive fault")
    add_common(reset)
    reset.set_defaults(func=_cmd_reset)

    serve_cmd = sub.add_parser(
        "serve", help="keep the servo on and accept HTTP commands"
    )
    add_common(serve_cmd)
    serve_cmd.add_argument("--host", help="bind address (default: config)")
    serve_cmd.add_argument("--port", type=int, help="port (default: config)")
    serve_cmd.set_defaults(func=_cmd_serve)
    return parser


def main() -> int:
    """Parses arguments and runs the selected command.

    Returns:
        Process exit code.
    """
    args = _build_parser().parse_args()
    verbose = getattr(args, "verbose", False)
    logging.basicConfig(
        level=logging.DEBUG if verbose else logging.INFO,
        format="%(relativeCreated)8.0f ms  %(message)s",
    )
    try:
        args.func(args)
    except (DriveError, ValueError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
