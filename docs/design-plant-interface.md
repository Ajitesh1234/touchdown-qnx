# Design note: one supervisory architecture, two simulated plants

Status: IMPLEMENTED (both plants run on QNX 8.0 in QEMU; results in `README.md`, `docs/ablation-results.md` and `docs/ablation-results-instrument.md`). Educational simulation only. Not flight software, not a medical device, no certification claims.

## Question this answers
Can one QNX fault-containment architecture (priorities, message passing, supervisor restart, independent monitor, diverse backup, CRC) protect two very different simulated control problems, while letting each plant define its own safe response?

Wording rule for README, Devpost and video: "one supervisory architecture tested against two simulated plant models". Never "two machines" or "two real systems".

## Plants
| | Plant 1: booster (`src/booster.h`, `src/plant_booster.h`) | Plant 2: surgical instrument (`src/instrument.h`) |
|---|---|---|
| Model | planar vertical landing, 1 kHz | single-axis insertion into a viscoelastic tissue block, 1 kHz |
| Dynamics | rocket equation, gimbal, tilt | free motion, then contact with F = k*pen + c*v (pen = penetration past the surface, Kelvin-Voigt) |
| Task | land softly | reach the target position (30 mm) and hold, without exceeding force or depth limits |
| Safe response chosen by the plant | `PSA_BACKUP` for every monitor trip: there is no state to stop in, so the only useful response is a better controller | `PSA_BACKUP` for a lost heartbeat or non-finite command; `PSA_RETRACT` for a force or depth envelope trip. A `PSA_HOLD` command (zero speed) is implemented in `plant_safe_cmd` but `plant_safe_action` never selects it, so it is not demonstrated |
| Envelope (from state only) | climbing, tilt, cannot stop in time | filtered force above 3.4 N, or depth more than 2.5 mm beyond the target |
| `PLANT_MONITOR_ALWAYS` | 0: the monitor stops watching once the backup is in command | 1: the envelope stays armed after the backup takes over |
| Controllers | primary: braking curve; backup: energy-based, written separately | primary: position tracking with a contact slow-down and a soft force ceiling; backup: square-root braking profile with a contact latch and force headroom, shares no code with the primary |
| Sensors | position, velocity, tilt (noise, dropouts) | tip position, tip speed, contact force (noise, dropouts) |
| Success | soft landing: vertical speed < 4.0 m/s, horizontal speed < 2.0 m/s, tilt < 0.15 rad, within 30 m of the pad | COMPLETED: within 0.5 mm of the target, stopped, for 1.0 s, no damage. SAFE_STOP: the safe action finished, no damage. DAMAGE: force above 5.0 N or penetration above 15 mm |

Tissue parameters (stiffness, damping, limits) are illustrative values chosen for the simulation, not measured tissue data. State this wherever they appear.

## Interface (compile-time)
`src/plant.h` includes `plant_booster.h` by default and `instrument.h` when `PLANT_INSTRUMENT` is defined (`src/touchdown_inst.c` is the three-line program that does this; build with `build.bat touchdown_inst -lm -lsocket`). The authoritative list is the comment block at the top of `src/plant.h`. Each plant provides:

    types      plant_t  cmd_t  meas_t  est_t  sensor_t
    physics    plant_init(p, scn[3])   plant_measure(p, &m)   plant_step(p, &cmd, dt)
               plant_t has int landed (0 running, then an outcome code) and double t
    control    ctrl_primary(&m, &c)   ctrl_backup_reset()   ctrl_backup_step(&m, &c)
    sensors    sensor_init(&s, seed)   sensor_read(&s, &truth, dt, &out)   (returns 0 on a dropout)
    estimator  est_update(&e, &m_or_NULL, dt, &out)                           (NULL = coast)
    safety     plant_envelope(&m) -> 0 or a reason code      plant_env_text(code)
               plant_safe_action(reason, &m) -> PSA_BACKUP | PSA_HOLD | PSA_RETRACT
               plant_safe_cmd(&p, safe, &cmd)   the command that implements the safe action
               plant_backup_failed_action(reason, &m)   what to do when the backup in command fails and no supervisor can replace it
    faults     plant_cmd_bug(&c)   a plausible silent software bug    plant_cmd_finite(&c)    plant_cmd_nan(&c)
    reporting  plant_sample  plant_outcome  plant_status  plant_result_text  plant_result_json  plant_final
    macros     PLANT_NAME  PLANT_T_MAX  PLANT_SCN_DEFAULT  PLANT_FAULT_T0  PLANT_FAULT_SPAN  PLANT_MONITOR_ALWAYS
               PLANT_CHANNELS  PLANT_SAMPLE_FMT  PLANT_CSV_SCN  PLANT_CSV_SCN_FMT  PLANT_CSV_FINAL  ...

Reasons that come from the monitor itself are `REASON_HEARTBEAT` (100) and `REASON_NONFINITE` (101); a plant's envelope codes are small positive integers.

What does NOT change between plants: roles and priorities, message format (seq from clock, ts, CRC-32), supervisor, the monitor's heartbeat and finite-command checks, fault injection, ablation harness, resource manager.

The monitor decides WHEN the vehicle is unsafe. The plant decides WHAT the safe response is.

## Known limits of the monitor
- The heartbeat-age and command-validity checks cover whichever controller is in command (the sim reports both controllers' state). If the backup in command fails: with a supervisor the monitor kills it and the supervisor restarts it; without one, `plant_backup_failed_action` decides (instrument: RETRACT; booster: none, there is no safe state).
- The booster monitor still disarms its state envelope after takeover (`PLANT_MONITOR_ALWAYS` is 0), so a silent harmful command from the backup (`dbug`) is not caught: all 20 booster flights crashed. The instrument keeps the envelope armed: no harm in 20 of 20.
- Tested (`docs/backup-faults.md`, 10 trials per cell): backup killed, hung, non-finite, harmful. Not tested: more than two faults, a fault in the monitor itself, faults arriving together.

## Regression rule
The booster must give identical results before and after any change to the shared architecture (same landings for the same seeds) before the second plant's numbers are trusted. `test/sim_host.c` and `test/ctrl_compare.c` run the booster alone; `test/inst_host.c` runs the instrument controllers alone. These are model checks on a normal PC, not QNX results.

## Evidence for plant 2 (separate results folder)
- Modes: naive, rt, rt_sup, rt_backup, qnx (5 of the 7; noest and nocrc were shown on plant 1).
- Conditions: none, none with degraded sensors, kill, hang, silent bug, corrupt bus, double fault, and bug and hang with degraded sensors (9 conditions).
- 10 trials per cell, paired scenarios (seed 12345), Wilson 95% intervals, QEMU virtual clock (`-icount`); 450 trials in `results/qnx-instrument/results.csv`, which has no repeated trial keys.
- Host and QNX results stay in separate files and are labelled.
