# TODO

- [x] Install Npcap (WinPcap API-compatible Mode) and verify `pysoem.find_adapters()`
- [x] Connect to drive, check `info` output (statusword, unit config)
- [x] Units: 1 unit = 1 um, CLI in mm (stroke 1560 mm)
- [x] Verify homing method 21 on hardware
- [x] Measure forward limit position from home (1540.536 mm) and set SOFT_LIMIT_MAX_MM
- [x] First move test (50 mm at 10 mm/s)
- [x] Detect drive power cycle (homed marker in 607Dh) — verified on hardware
- [x] Stop during move and during homing (set-point stop, no Halt) — verified on hardware
- [x] HTTP server: enable/move/hold/stop/home/disable, 400/404/409 errors,
  Ctrl+C shutdown — verified on hardware

## Next
- [ ] Robot arm on the rail: measure `position_error_mm` during arm motion,
  tune drive gains if needed
- [ ] Re-check move time, position window and acceleration with the arm load
- [ ] Decide how the arm reacts when the rail goes free (power loss, link
  loss, drive fault)
- [ ] Move to NUC: Ubuntu + Docker (Linux ifname, NET_RAW, host network,
  cycle-time check)
