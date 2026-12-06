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
- A new set-point (6040h bit 4) sent while the drive is still moving is acknowledged but
  ignored. Right after servo-on the motor settles by ~20 um, which clears "target reached"
  with the 0.02 mm window, so moves wait for 6041h bit 10 before sending a new set-point.
- Reference (local only, not in the repo): `docs/E-RME.pdf` drive manual (chapter 5 CiA 402,
  chapter 6 EtherCAT), `docs/LAMC_ECY_pg34.pdf` actuator catalog (p.34). Wiring: `docs/wiring.md`.
