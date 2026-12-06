# TODO

- [x] Install Npcap (WinPcap API-compatible Mode) and verify `pysoem.find_adapters()`
- [x] Connect to drive, check `info` output (statusword, unit config)
- [x] Units: 1 unit = 1 um, CLI in mm (stroke 1560 mm)
- [x] Verify homing method 21 on hardware
- [x] Measure forward limit position from home (1540.536 mm) and set SOFT_LIMIT_MAX_MM
- [x] First move test (50 mm at 10 mm/s)
- [x] Detect drive power cycle (homed marker in 607Dh) — verified on hardware
