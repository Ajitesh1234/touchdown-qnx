# When the recovery mechanism itself fails: compound-fault results

Educational simulation. All results are QNX 8.0 in QEMU with the `-icount` virtual clock, not hardware latency. Raw rows: `results/qnx-backup-faults/booster.csv` and `instrument.csv`. Reproduce: `sh /tmp/backup_faults.sh` in the VM, then `get_results_bf.bat` and `python tools\analyze.py` (commands in the README).

## What was tested
The primary hangs (fault time randomised between runs, same scenarios as the ablation), the monitor fails over to the backup, and 3 s later the controller in command, the backup, fails as well:

| Fault | Second fault |
|---|---|
| `double` | the backup is killed (SIGKILL) |
| `dhang` | the backup hangs in a busy loop |
| `dnan` | the backup sends non-finite commands |
| `dbug` | the backup keeps running and heartbeating but sends a harmful finite command (booster: zero thrust; instrument: full-speed forward) |

Two architectures contain the monitor: **backup + monitor, no supervisor** (`rt_backup`) and the **full architecture** (`qnx`). 4 faults x 2 architectures x 2 plants x 10 trials = 160 trials, clean sensors.

## What the monitor does now
It checks the heartbeat age (over 50 ms) and command validity of whichever controller is in command; the sim reports both controllers' state. If the backup in command fails: with a supervisor the monitor kills it and the supervisor restarts it (a 150 ms grace period stops it judging the new process before its first command); without a supervisor the plant's `plant_backup_failed_action` decides: the instrument retracts, the booster has no safe state. The booster actuator driver also now ignores non-numbers and keeps the last actuator position, as the instrument driver already did.

## Results
| Second fault | Booster, no supervisor | Booster, full | Instrument, no supervisor | Instrument, full |
|---|---|---|---|---|
| `double` | 0/10 landed | 10/10 landed | 10 no harm (1 completed, 9 safe stops) | 10/10 completed |
| `dhang` | 0/10 | 10/10 | 10 no harm (1 completed, 9 safe stops) | 10/10 completed |
| `dnan` | 0/10 | 10/10 | 10 no harm (1 completed, 9 safe stops) | 10/10 completed |
| `dbug` | 0/10 | 0/10 | 10 no harm (1 completed, 9 safe stops) | 10 no harm (1 completed, 9 safe stops) |

Per-cell tables with 95% intervals, recovery times and second-fault counts: [`backup-faults-booster.md`](backup-faults-booster.md) and [`backup-faults-instrument.md`](backup-faults-instrument.md).

- **The supervisor is what saves the booster.** Without it every booster compound-fault flight crashed (0 of 40); with it the three faults it can handle landed 30 of 30, with touchdown speeds 1.66 to 1.79 m/s.
- **A safe state changes the picture.** With no supervisor the instrument retracted and did no harm in every trial; the booster, with no safe state, crashed.
- **What it cannot do:** `dbug` crashed all 20 booster flights (touchdown 66 to 157 m/s). The booster monitor keeps its state envelope disarmed after takeover and there is no safe state or third controller. Not fixed, stated as a limit.
- **Time from the second fault to the first recovery action (median, virtual time):** `double` 8 ms (booster) and 6 ms (instrument) with a supervisor, 52 ms without one (the monitor's heartbeat check); `dhang` 52 ms; `dnan` 12 ms; instrument `dbug` 462 ms (no supervisor) and 470 ms (full), the time for force or depth to leave the envelope. Peak force in the `dbug` runs reached 3.48 N, above the monitor's 3.4 N limit and below the 5.0 N damage limit.
- **The second fault did not always fire.** On the instrument, the trial with the fault at 7.41 s finished before 10.41 s, so 9 of 10 trials per cell received the second fault (the booster: 10 of 10). That trial ended COMPLETED in every instrument cell, which is why each no-supervisor cell, and the full-architecture `dbug` cell, contains one completion. Among the 9 that did receive it: full architecture 9 of 9 completed for `double`, `dhang`, `dnan`; no supervisor 9 of 9 safe stops.
- Limits: 10 trials per cell; four backup faults only; no third fault; no fault in the monitor itself; sensor noise and tissue parameters are illustrative.

## Regression check after the change
`scripts/regression.sh` re-ran the published clean-sensor cells of the two architectures that contain the monitor (none, kill, hang, bug, corrupt, double; 10 trials each, both plants, 240 trials). `tools/compare_runs.py` compared them with the committed CSVs:

| Plant | Cells compared | Differences |
|---|---|---|
| Booster | 12 | none (outcomes and restart counts identical) |
| Instrument | 12 | one cell: `rt_backup` double fault, trials 3 and 4 changed from COMPLETED to SAFE_STOP (the monitor now sees the dead backup and retracts instead of letting a stale command run on). No-harm stays 10 of 10. |

The degraded-sensor cells and the modes without the monitor (naive, rt, rt_sup) were not re-run: the monitor is not part of those modes.
