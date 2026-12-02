# Design note: one supervisory architecture, two simulated plants

Status: DRAFT for review. Not implemented yet. Educational simulation only. Not flight software, not a medical device, no certification claims.

## Question this answers
Can one QNX fault-containment architecture (priorities, message passing, supervisor restart, independent monitor, diverse backup, CRC) protect two very different simulated control problems, while letting each plant define its own safe response?

Wording rule for README, Devpost and video: "one supervisory architecture tested against two simulated plant models". Never "two machines" or "two real systems".

## Plants
| | Plant 1: booster (exists) | Plant 2: surgical instrument (new) |
|---|---|---|
| Model | planar vertical landing, 1 kHz | single-axis insertion into a viscoelastic tissue block, 1 kHz |
| Dynamics | rocket equation, gimbal, tilt | free motion, then contact with F = k*x + c*xdot (x = penetration past the surface) |
| Task | land softly | reach a target depth without exceeding force or depth limits |
| Safe response | none that "stops" the vehicle: only a better controller (backup) | HOLD or RETRACT, chosen from simulated force and position |
| Envelope (from state only) | tilt, climbing, cannot stop in time | force limit, depth limit, velocity limit |
| Controllers | primary: braking-curve; backup: energy-based (exist) | primary: position/force tracking; backup: separately written, force- and depth-limited, shares no code with the primary |
| Sensors | position, velocity, tilt (noise, dropouts, drift) | position, velocity, force (noise, dropouts) |
| Success | |vz|<4.0, |vx|<2, |theta|<0.15, |x|<30 | reaches target band, force and depth never above limit, ends held or retracted |

Tissue parameters (k, c, limits) are illustrative values chosen for the simulation, not measured tissue data. State this wherever they appear.

## Interface (compile-time: -DPLANT_BOOSTER or -DPLANT_INSTRUMENT)
A small header `plant.h` selects one plant. Each plant provides:

    plant_t, cmd_t, meas_t          state, command, sensor reading
    plant_init(p, scenario)         scenario = start conditions from the run seed
    plant_measure(p, m)             sensor reading (noise added by the sensor layer)
    plant_step(p, cmd, dt)          physics step; sets p->done = 0 running, 1 success, 2 failure
    ctrl_primary(m, cmd)            design A
    ctrl_backup(m, cmd)             design B, separately written
    plant_envelope(m)               0 ok, else reason code (state only, never compares controllers)
    plant_safe_action(m, reason)    what the plant wants when the monitor trips (HOLD, RETRACT, BACKUP_TAKEOVER)

What does NOT change: roles and priorities, message format (seq from clock, ts, CRC-32), supervisor, monitor logic (heartbeat, finite command, envelope), fault injection, ablation harness, resource manager.

The monitor decides WHEN the vehicle is unsafe. The plant decides WHAT the safe response is.

## Regression rule
After the refactor the booster must give identical host results to today (same landings and touchdown numbers for the same seeds) before any plant-2 work is trusted.

## Evidence plan for plant 2 (reduced ablation, separate results folder)
- Modes: naive, rt, rt_sup, rt_backup, qnx (5 of the 7; noest/nocrc already shown on plant 1).
- Faults: none, kill, hang, silent bug, corrupt bus, double fault (+ degraded sensors where cheap).
- 10 trials per cell, paired scenarios, Wilson 95% CI, QEMU virtual clock (-icount), results in results/qnx-instrument/.
- Host and QNX results stay in separate files and are labelled.

## Cut line
If plant 2 does not run on QNX by Dec 7, fall back to a drone (reuses booster physics) and keep the interface work.
