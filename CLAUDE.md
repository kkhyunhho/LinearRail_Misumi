# Project instructions

- EtherCAT master: pysoem (needs Npcap on Windows). Drive manual: `docs/E-RME.pdf` (local, git-ignored). Wiring: `docs/wiring.md`.
- `erme_drive.py`: drive class (PDO mapping, CiA 402 state machine, PP move, homing, stop, homed marker).
- `rail.py`: `LinearRail` in mm with range/speed/homed checks; shared by the CLI and the server.
- `server.py`: HTTP/JSON server (stdlib) that keeps the servo on; started by `python main.py serve`.
- `main.py`: CLI entry point.
- Drive supports PP/PV/HM in Free Run; CSP/CSV/CST need DC sync (not implemented).
- A robot arm rides on the rail: never add code paths that turn the servo off implicitly while the server runs.
- Never move the axis in tests without confirming stroke limits and the homing method with the user.
