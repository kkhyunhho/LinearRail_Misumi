# LinearRail_Misumi

Python control of a Misumi linear rail driven by an **E-RME linear servo drive (EtherCAT type)**,
using [pysoem](https://github.com/bnjmnp/pysoem) (SOEM EtherCAT master).

## Requirements
- Windows + [Npcap](https://npcap.com) installed with **"WinPcap API-compatible Mode"**
- Python 3.14+, `pip install -r requirements.txt`
- A dedicated Ethernet port connected to the drive's **CN3 (IN)** port

## Usage
```bash
python main.py adapters      # find the adapter name, set it in config.yaml
python main.py info          # status, position (mm), limit/home sensors
python main.py home          # method 21: home switch, reverse direction
python main.py move 100      # absolute move to 100 mm
python main.py move -5 --relative --velocity 5
python main.py reset         # clear fault
```

The adapter name and slave position are read from `config.yaml`;
override them with `--ifname` / `--slave`.

One-shot commands turn the servo **off** when they finish, so the rail is free between them.

## Server (holds position)
A robot arm rides on the rail, so the rail must not be pushed by its reaction forces.
`serve` keeps the servo **on** and holds position between commands:

```bash
python main.py serve         # http://127.0.0.1:8000 (host/port in config.yaml), Ctrl+C to stop
```

| Method | Path | Body (JSON) | Notes |
|---|---|---|---|
| GET | `/status` | | `homed`, `enabled`, `moving`, `fault`, `position_mm`, `position_error_mm`, sensors, `last_error` |
| POST | `/enable` | | servo on, hold current position |
| POST | `/disable` | | servo off: **the rail becomes free** |
| POST | `/home` | `method`, `fast`, `slow`, `accel`, `wait` | servo stays on afterwards |
| POST | `/move` | `position` (required), `velocity`, `accel`, `relative`, `no_limit`, `wait` | servo stays on afterwards |
| POST | `/stop` | | decelerate and hold; a waiting move/home returns an error |
| POST | `/reset` | | clear a drive fault (servo is off afterwards) |

`wait` defaults to `true` (respond when the motion ends). With `"wait": false` the motion runs
in the background; poll `/status` (`moving`, `last_error`). A second motion while one is running
returns **409**. Example:

```bash
curl -X POST http://127.0.0.1:8000/move -H "Content-Type: application/json" -d "{\"position\": 100}"
```

Safety with the robot arm:
- The linear motor has **no brake**. The rail is free whenever the servo is off: server stopped,
  `/disable`, drive fault, power loss, or EtherCAT link loss. Only move the arm while `/status`
  reports `enabled: true`, `fault: false`, `moving: false`.
- Do not move the arm and the rail at the same time. While the arm shakes the rail, the drive may
  not report "target reached" (0.02 mm window), so a new rail move can wait and time out.
- `position_error_mm` shows how far the arm pushes the rail away from its target (while the rail
  is not moving; during a move it is the remaining distance). Check it during arm motion; if it is too large, tune the drive gains. Following errors above 10 mm fault the drive.
- Holding force is limited by the actuator (rated 203 N, peak 812 N, horizontal payload up to 50 kg).
- The server has no authentication. Keep `host: 127.0.0.1` unless the network is trusted.

## Notes
- Drive runs in **Free Run** mode; Profile Position (PP, mode 1) and Homing (HM, mode 6) are used.
- PDO mapping (set at startup): RxPDO 1600h = 6040h, 607Ah, 6060h / TxPDO 1A00h = 603Fh, 6041h, 6061h, 6064h, 606Ch, 60FDh.
- Actuator E-RBM12-M-1560 (1560 mm stroke, 1 um encoder). P00.08 = 20000 = encoder resolution,
  so 1 user unit = 1 um; the CLI works in mm.
- Sensors on CN1: DI2 POT (N.C), DI3 NOT (N.C), DI4 HOME (N.O). Home switch is next to the reverse limit.
- Encoder is incremental: home again after every drive power cycle. Move targets
  are checked on the PC side (0 to 1535.536 mm; forward limit switch measured at 1540.536 mm from home), which is only meaningful after homing.
- The drive's own software limit (607Dh) is kept at the full range; range checks are done on
  the PC side. Hardware limits (POT/NOT) stay active.
- Power-cycle detection: 607Dh is not saved by the drive and returns to INT32_MAX at power-on.
  After a successful homing its upper value is set to INT32_MAX - 1 as a "homed" marker
  (written only while the servo is off: the drive rejects 607Dh writes when enabled);
  `move` refuses to run without it (`--no-limit` skips the check). `info` shows `homed`.
- All speed options are capped at 100 mm/s.
- Set-points use "change immediately" (6040h bit 5): a new set-point sent during motion is
  accepted and the axis changes course (verified). `stop` uses this to send the stopping point
  instead of Halt (bit 8), because the drive does not acknowledge set-points while halted.
- Moves still wait for 6041h bit 10 before sending a set-point. Early moves sometimes did
  nothing without this wait; the cause could not be reproduced later.
- Reference (local only, not in the repo): `docs/E-RME.pdf` drive manual (chapter 5 CiA 402,
  chapter 6 EtherCAT), `docs/LAMC_ECY_pg34.pdf` actuator catalog (p.34). Wiring: `docs/wiring.md`.
