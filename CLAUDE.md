# Project instructions

- EtherCAT master: pysoem (needs Npcap on Windows). Drive manual: `docs/E-RME.pdf` (local, git-ignored). Wiring: `docs/wiring.md`.
- `erme_drive.py`: drive class (PDO mapping, CiA 402 state machine, PP move, homing).
- `main.py`: CLI entry point.
- Drive supports PP/PV/HM in Free Run; CSP/CSV/CST need DC sync (not implemented).
- Never move the axis in tests without confirming stroke limits and the homing method with the user.
