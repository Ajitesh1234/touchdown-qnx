# Touchdown

**A fault-injection and recovery testbed for safety-critical control on QNX 8.0.** A simulated vertical-landing rocket booster is flown by a flight computer that is deliberately attacked with killed processes, crashes, hangs, memory leaks, CPU hogs, silent logic bugs and corrupted messages, and then *measured*: over **730 trials on QNX 8.0 in QEMU**, we find out which design layer saves the flight, how fast, and what it cannot do. The same supervisory architecture is then run against a **second, very different simulated plant** (a single-axis instrument inserted into compliant tissue, **450 more QNX trials**; 160 further trials fail the backup as well), where the plant itself defines what the safe response is.

> **Educational simulation. Not flight software, not certified, not for any real vehicle.** All timings are virtual-clock timings from QEMU emulation, not hardware latency.

## The problem it addresses

Software for vehicles, robots and other safety-critical systems must keep working when a part of it fails. In practice the failure-handling design (restart, redundancy, monitoring) is argued from diagrams, and rarely measured early. Teams building on QNX need a cheap way to ask: *if this process crashes, hangs, goes silently wrong, or its messages are corrupted, does the system still do its job, and which mechanism is responsible?*

Touchdown is a small, open, reproducible answer for QNX: a worked **redundancy pattern** (independent backup controller, safety monitor, supervisor, integrity-checked messages), a **fault-injection and ablation harness** you can point at your own design, and a **codelab** that teaches the QNX features behind it. Vertical landing is the first test subject because it is unforgiving: there is no safe state to stop in, so every failure shows up as a crash or a landing. The second plant has the opposite property: an instrument inside tissue *can* back out (retract). The architecture is written against a small plant interface (`src/plant.h`) so that **the monitor decides when the system is unsafe and the plant decides what the safe response is**.

Why this pattern matters beyond rockets: any robot or vehicle whose controller can fail while an actuator is moving needs the same questions answered (surgical and other medical robots, factory and warehouse robots, drones, vehicles). QNX describes surgical robotics among the markets its real-time OS serves ([The Robot Report](https://www.therobotreport.com/in-surgical-robotics-buying-time-can-save-lives-explains-blackberry-qnx/)). Touchdown does not claim to be any of those systems. It is an educational, measurable pattern.

## Why a real-time OS like QNX

| Need | What QNX provided here | Evidence |
|---|---|---|
| Predictable timing under load | Strict priority scheduling (`SCHED_FIFO`) | Max loop jitter 1.5-4 us with CPU hogs running, against 15,000 us for the same loop at default priority (`docs/timing-results.md`) |
| A failed part must not take others down | Process isolation; roles are separate processes | Killed controller replaced 11 ms later; kernel trace in `docs/trace-kill-recovery.md` |
| Safe communication between the control roles | Native message passing with priority control (`_NTO_CHF_FIXED_PRIORITY`) | The control path is `MsgSend`/`MsgReceive`/`MsgReply` (telemetry and fault flags use shared memory, see Limits); we caught a silent priority-inheritance trap |
| Hardware behind a standard interface | A resource manager serving `/dev/rocket/imu` and `/dev/rocket/gimbal` | A full landing flown with plain `read`/`write`/`devctl` |

An honest finding: **real-time scheduling alone rescued no faulted flight** (0 of 70). QNX gives the foundation; the redundancy architecture built on top is what saves the vehicle.

## Results at a glance

Seven architectures, each adding one layer, flown on identical random scenarios (10 trials per cell, QNX 8.0 in QEMU). Full tables with 95% confidence intervals: [`docs/ablation-results.md`](docs/ablation-results.md).

| Architecture | Landed, 70 single-fault trials | Landed, 20 double-fault trials |
|---|---|---|
| naive (no priorities, no supervision, no backup) | 0 | 0 |
| + real-time priorities | 0 | 0 |
| + supervisor restart | 20 (kill only) | 0 |
| + independent backup and monitor | 70 | 0 |
| **full architecture** | **70** | **20** |

Same code, same fault, same moment (a `kill` of the flight controller 8 s into the descent):

| | Full architecture | Naive |
|---|---|---|
| Outcome | Soft landing, about 3 m/s | Crash, 45.2 m/s in the latest run (the crash speed varies from run to run; the naive flight never lands) |
| Recovery | Supervisor restarted the controller about 11 ms after the kill | Nothing restarts it |
| Sim-loop jitter (max) | 3.5 us, 0 misses | about 4,600 us, 12 to 40 missed deadlines (varies; 40 in the latest run) |

## One architecture, two simulated plants

The same program (`src/touchdown.c`: priorities, message passing, supervisor, monitor, diverse backup, CRC, fault injection, ablation harness) was compiled against two plant models through `src/plant.h`. Each plant supplies its physics, sensors, two separately written controllers, a safety envelope and its own safe response. To be exact: this is **one supervisory architecture tested against two simulated plant models**, not two real machines.

| | Plant 1: booster (`src/plant_booster.h`) | Plant 2: instrument insertion (`src/instrument.h`) |
|---|---|---|
| Model | planar vertical landing, 1 kHz | single-axis tip entering a viscoelastic tissue block (`F = k*x + c*v`, after contact), 1 kHz |
| Safe response | none that stops the vehicle; the only useful response is a better controller (backup takes over) | RETRACT, chosen by the plant, when the safety envelope is violated; a lost controller still gets the backup |
| Envelope (filtered state only) | tilt, climbing, cannot stop in time | force limit, depth limit |
| Silent bug means | commands zero thrust | drives forward at full speed |
| Success | soft landing | target reached and held, no damage (COMPLETED); or the safe action finished (SAFE_STOP) |

Instrument results, QNX 8.0 in QEMU, 10 trials per cell, identical scenarios (450 trials; full tables with 95% intervals in [`docs/ablation-results-instrument.md`](docs/ablation-results-instrument.md), raw rows in `results/qnx-instrument/results.csv`). **No harm** = COMPLETED + SAFE_STOP, so it is not the same as finishing the task:

| Architecture | No harm, 60 single-fault trials | of which task completed | No harm, 10 double-fault trials | No harm, 20 no-fault trials |
|---|---|---|---|---|
| naive | 0 | 0 | 0 | 20 |
| + real-time priorities | 0 | 0 | 0 | 20 |
| + supervisor restart | 10 (kill only) | 10 | 0 | 20 |
| + independent backup and monitor (no restart) | 60 | 40 | 10 (1 completed, 9 safe stop; re-run after the monitor change, first run 3 and 7) | 20 |
| **full architecture** | **60** | **40** | **10 (all completed)** | **20** |

What the instrument data supports:
- As on the booster, real-time priorities alone saved no faulted flight (0 of 60).
- A silent bug (the primary drives forward at full speed) was never completed by the full architecture, but it did no harm in 20 of 20 flights (with and without degraded sensors): the monitor tripped the depth or force envelope and the plant's RETRACT finished (median about 0.67 s from injection to the safe action, virtual time).
- A double fault left the backup-plus-monitor architecture without a supervisor with no tissue damage in 10 of 10 flights (1 completed, 9 safe stops in the re-run after the monitor change; 3 and 7 in the first run), where the same architecture on the booster landed 0 of 20. The reason is a plant-level difference, stated plainly: the instrument plant keeps the monitor's envelope armed after the backup takes over (`PLANT_MONITOR_ALWAYS`), and a safe state exists. The full architecture completed all 10.
- Median recovery (virtual time): kill 11 ms (supervisor restart), hang and corrupt bus 56 to 58 ms (monitor failover).

Limits specific to this plant: it is an **educational simulation, not a medical device, not clinical software, and makes no certification claim**. Stiffness, damping, force and depth limits and sensor noise are **illustrative values chosen for the simulation, not measured tissue data**. RETRACT uses the true tip and surface positions, a simulation shortcut. Each cell has 10 trials. The controllers were tuned on a scenario family; a host check on two other scenario seeds (`test/inst_host.c`) also completed 300 of 300 for each controller, but this is still a simulation.

## Start here

- **Codelab (tutorial):** [`docs/codelab.md`](docs/codelab.md). Build the control loop step by step on QNX 8.0 in QEMU.
- **Ablation results:** [`docs/ablation-results.md`](docs/ablation-results.md) and the raw rows in `results/qnx/results.csv` (booster); [`docs/ablation-results-instrument.md`](docs/ablation-results-instrument.md) and `results/qnx-instrument/results.csv` (instrument).
- **Compound faults (the backup fails too):** [`docs/backup-faults.md`](docs/backup-faults.md).
- **What is recovered, what stops safely, what is outside the guarantees:** [`docs/failure-coverage.md`](docs/failure-coverage.md).
- **Reproducing the results (seed, conditions, commands, trial counts, duplicate rows):** [`docs/reproducing.md`](docs/reproducing.md).
- **Raw QNX run transcript (resource manager, self-test, regression, smoke tests):** [`results/qnx-verification/`](results/qnx-verification/).
- **Design note for the plant interface:** [`docs/design-plant-interface.md`](docs/design-plant-interface.md).
- **Timing and trace evidence:** [`docs/timing-results.md`](docs/timing-results.md), [`docs/trace-kill-recovery.md`](docs/trace-kill-recovery.md).
- **Run it:** "Build and run" below. Tested with QNX SDP 8.0, target x86_64, QEMU 11.1.0.

## Where QNX is used

| QNX feature | Where | Why it matters here |
|---|---|---|
| **Native message passing**: `ChannelCreate`, `ConnectAttach`, `MsgSend`, `MsgReceive`, `MsgReply` | `src/ipc.h`, `src/touchdown.c` | The control path. The plant is a message server; both controllers and the monitor are clients. The kernel serialises every command and measurement, so there is no shared-memory race in the control path. |
| **Timer pulses**: `timer_create` + `SIGEV_PULSE_INIT` | `src/ipc.h` | The 1 kHz plant tick arrives as a pulse on the same channel as the client messages, so one `MsgReceive` loop serves both. |
| `_NTO_CHF_FIXED_PRIORITY` | `src/ipc.h` | Without it the receiving thread adopts the sender's priority. We hit this: `pidin` showed the loop at priority 10 instead of 50 (see `docs/timing-results.md`). |
| Real-time priorities, `SCHED_FIFO` (`pthread_setschedparam`) | `src/touchdown.c` `set_sched`, `rt_prio` | Plant 60, supervisor 57, monitor 56, backup 53, primary 52. Injected faults run at ordinary priority 10. |
| Fixed-priority discipline for a runaway task | monitor kills a hung primary | A hung real-time task starves everything below it on one CPU. We hit this in testing: the supervisor and backup were starved until a higher-priority monitor killed it. |
| Process isolation + `fork`/`waitpid` supervision | `src/touchdown.c` | Each role is its own process; a crash cannot corrupt another. The supervisor restarts dead roles. |
| `mlockall` | `rt_prio` | Keeps real-time processes' memory resident. |
| **`tracelogger` / `traceprinter`** kernel tracing | `scripts/trace.sh`, `tools/trace_summary.py`, `docs/trace-kill-recovery.md` | The kernel's own record of a kill and recovery (kill to dead thread 0.55 ms, replacement process started 11 ms after the kill, priorities confirmed). |
| **Resource manager**: `dispatch_create`, `resmgr_attach`, `iofunc_*`, `devctl` | `src/rocket_rm.c`, `src/rocket_dev.h`, `src/rocket_ctl.c`, `scripts/rm_demo.sh` | The simulated hardware appears as `/dev/rocket/imu` (read-only) and `/dev/rocket/gimbal` (write-only), so a client talks to it with plain `open`/`read`/`write`/`devctl`, like a real driver. A full landing was flown through these device files (see below). |
| `pidin`, `slog2info` | development | Verifying actual priorities and system state. |
| `procmgr_ability` with `PROCMGR_AOP_LOCK` | `src/rocket_rm.c` `rm_drop_privileges` | After attaching its paths, the resource manager denies and locks every process ability (verified: `rocket_rm: privileges dropped`; selftest and landing unchanged). |
| Fixed-priority resource-manager channel (`ChannelCreate(_NTO_CHF_FIXED_PRIORITY ...)` + `dispatch_create_channel`) | `src/rocket_rm.c` `rm_dispatch_create` | The resource manager runs at `SCHED_FIFO` 40 and keeps it while serving a client. With the default `dispatch_create()` channel `pidin` showed priority 10 (the client's); with this channel it shows 40f. |

## Architecture

![Process architecture as implemented](docs/architecture.png)

The same structure in text:

```
                      MsgSend GET / SET            +------------------------+
   primary  ------------------------------------>  |  sim                   |
   backup   ------------------------------------>  |  plant + message server|  1 kHz timer pulse
   monitor  ---- MsgSend MON / switch ---------->  |  (owns all state)      |  on the same channel
                                                   +------------------------+
   supervisor (parent): fork/waitpid, restarts dead roles          |  telemetry (shared memory, read-only)
   monitor: switches to backup, SIGKILLs a faulty primary          v
   chaos: injects faults                                 web server -> dashboard (browser)
```

- `sim`: the plant and the **message server**. It owns the planar booster model (altitude, drift, tilt, gimbal, throttle limits, fuel), runs it at 1 kHz from a timer pulse, and is the only writer of vehicle state and commands.
- `primary` / `backup`: 100 Hz landing controllers (clients of the sim) with **different designs**. The primary tracks a braking-speed curve; the backup is energy-based (stop-height ignition, feed-forward on the required deceleration, time-to-go lateral guidance) and shares no code with the primary.
- `monitor`: **independent vehicle-state supervision.** It polls the sim by message for the heartbeat age (>50 ms = failure) and command sanity of whichever controller is in command, and a **safety envelope** judged from the filtered vehicle state only (for the booster: climbing, excessive tilt, or needing more deceleration than is safely available). It never compares the two controllers' commands. When it trips, `plant_safe_action()` says what to do: switch to the backup and kill the faulty primary, or apply the plant's own safe command (RETRACT on the instrument). If the backup in command fails, it kills the backup so the supervisor restarts it or, with no supervisor, asks the plant for its safe action (the booster has none).
- `supervisor`: restarts any dead controller or monitor.
- `chaos`: injects `kill`, `segv`, `hang`, `leak`, `hog`, `bug`, `corrupt` and `double` at a chosen time. The compound faults `dhang`, `dnan` and `dbug` hang the primary and, 3 s later, make the backup in command hang, send non-finite commands, or send harmful finite commands. `bug` is a silent logic bug defined by the plant: the primary keeps running and heartbeating but sends a harmful command (booster: zero thrust; instrument: full-speed forward).
- `touchdown serve`: small HTTP server that runs a mission on request and returns the recorded flight as JSON for the dashboard.
- `touchdown bench`: repeat trials with random starts and fault times, reporting landings and recovery latency.
- `plant.h`: the plant interface. `plant_booster.h` wraps the original `booster.h` / `noise.h` / `estimator.h` unchanged; `instrument.h` is the second plant. `touchdown_inst.c` builds the same program against the instrument. `booster.h` is also compiled and tested on a normal PC (`test/`).

**Naive mode** is the same binary with: no real-time priorities, no monitor, no restarts.

## Other measurements (QNX 8.0 in QEMU, `-icount` virtual clock)

- 13-case fault matrix (`scripts/matrix.sh`): every `qnx` case landed; `naive` crashed on kill, segv, bug and corrupt. Max sim-loop jitter in `qnx` runs 3 to 4 us with 0 misses; `naive` about 4.6 ms.
- Full 1 kHz timer loop at real-time priority 50 with CPU hogs: max jitter 1.5 us, 0 misses; the same loop at default priority: about 15 ms max jitter and thousands of missed deadlines (`docs/timing-results.md`).
- 10-trial repeats per fault (`scripts/trials.sh`) and the 730-trial ablation study above; kernel trace of a kill and recovery in `docs/trace-kill-recovery.md`.

## Honest measurements

- Everything runs in QEMU software emulation (no hardware acceleration was available), using QEMU's `-icount` virtual clock for repeatable timing.
  Numbers are **virtual-time** results that show how the QNX scheduler treats priorities. They are **not** hardware latency figures.
- Timing from a plain QEMU clock on Windows was dominated by host timer noise, which is why `-icount` is used (details in `docs/timing-results.md`).
- Single machine. Each ablation cell has 10 trials, so only large differences (0 of 10 against 10 of 10) are clearly separated; one-flight differences are inside the 95% intervals.
- The dashboard replays a recorded flight at real-time speed; the VM itself runs the mission faster than wall-clock.

## Build and run

Tested with: **QNX Software Development Platform 8.0** on Windows, target `x86_64` (`qcc -Vgcc_ntox86_64`), **QEMU 11.1.0** (TCG), image built with `mkqnximage`.

1. Open a QNX shell: `qnxshell.bat` (edit the paths at its top if your install differs).
2. Build, boot the VM and copy files: `prepare.bat` (runs `build.bat touchdown -lm -lsocket` and `build.bat touchdown_inst -lm -lsocket`, boots `vm.bat`, copies `build\touchdown`, `build\touchdown_inst`, `web\index.html` and the test scripts with scp; password `root` on the dev image). scp does not keep the execute bit, so in the VM run `chmod +x /tmp/touchdown /tmp/touchdown_inst /tmp/rocket_rm /tmp/rocket_ctl` once.
3. At the VM `#` prompt run `sync`, then quit that VM with Ctrl+A then X (never by closing the window), then boot with the virtual clock: `vm.bat icount`
4. In the VM, run one of:
   - `/tmp/touchdown serve 8080 /tmp/index.html` then open `http://localhost:8080`, choose a fault, press **Run A/B**.
   - `sh /tmp/matrix.sh`: 11 fault cases, compact report.
   - `sh /tmp/trials.sh`: repeat trials with recovery latency.
   - `sh /tmp/experiment.sh 10`: the ablation study (writes `/tmp/results.csv`; `get_results.bat` copies it out, then `python tools\analyze.py results\qnx\results.csv docs\ablation-results.md`).
     The default `CONDS` in `scripts/experiment.sh` holds the nine single-fault conditions. The published booster study has eleven: add the two double-fault conditions with `CONDS="none:1:0.01 none:3:0.10 kill:1:0.01 hang:1:0.01 bug:1:0.01 corrupt:1:0.01 kill:3:0.10 hang:3:0.10 bug:3:0.10 double:1:0.01 double:3:0.10"`. In `results/qnx/results.csv` the `rt_sup` double-fault cells were run twice (750 rows, 730 unique trial keys); `tools/analyze.py` keeps the first row of each key and states the repeat in the data note at the top of `docs/ablation-results.md`. The repeated rows have the same outcomes; only timing fields and touchdown speed differ. Both copies of every repeated key are kept in `results/qnx/repeated-trial-rows.csv`; `results/qnx/results.csv` itself is unchanged.
   - `/tmp/touchdown_inst qnx hang 5`: one flight of the second plant. The instrument ablation: `BIN=/tmp/touchdown_inst OUT=/tmp/results_inst.csv CONDS="none:1:0.01 none:3:0.10 kill:1:0.01 hang:1:0.01 bug:1:0.01 corrupt:1:0.01 double:1:0.01 bug:3:0.10 hang:3:0.10" sh /tmp/experiment.sh 10 naive rt rt_sup rt_backup qnx`, then `get_results_inst.bat` and `python tools\analyze.py results\qnx-instrument\results.csv docs\ablation-results-instrument.md`.
   - `sh /tmp/rm_demo.sh`: the resource manager demo (`prepare.bat` builds `rocket_rm` and `rocket_ctl` too).
   - `sh /tmp/trace.sh`: kernel trace of a kill and recovery (then `trace_get.bat`, `trace_print.bat`, `tools/trace_summary.py`).

Command-line runs without the dashboard: `/tmp/touchdown qnx kill 8`, `/tmp/touchdown naive kill 8` (mode, fault, injection time in simulated seconds); `/tmp/touchdown bench qnx hang 10`.
Faults: `none kill segv hang leak hog bug corrupt double dhang dnan dbug`. Compound-fault batch: `sh /tmp/backup_faults.sh` (then `get_results_bf.bat`).

Re-record the dashboard flights inside QNX (so the page replays QNX telemetry): in the VM run `/tmp/touchdown serve 8080 /tmp/index.html`, then on Windows `python tools\make_recordings.py --url http://localhost:8080 --source qnx`; for the instrument scene run `/tmp/touchdown_inst serve 8080 /tmp/index.html` and `python tools\make_recordings.py --url http://localhost:8080 --source qnx --plant instrument`. Each command rewrites `web/index.html` in place.

Host-side tests (normal PC, gcc, no QNX needed): `gcc -O2 -DPLANT_INSTRUMENT -o inst_host test/inst_host.c -lm && ./inst_host 0` (instrument controllers, 300 scenarios; argument 0 primary, 1 backup); `gcc -O2 -o sim_host test/sim_host.c -lm && ./sim_host`; `test/ctrl_sweep.c` compares the two controllers on 300 random starts (primary landed 253, backup 287; the backup was tuned on a different set); `test/env_test.c` checks the safety envelope (0 false alarms in 300 healthy flights, 98 of 100 landings after a silent zero-thrust bug).
The IPC layer in `src/ipc.h` has a Linux stand-in so the program logic can be tested on a normal PC; QNX is the real target.

## Fault-resilience ablation study (QNX, 730 trials)

Seven architectures were flown on identical random scenarios (same start positions, descent speeds and fault times) under eleven conditions: no fault, degraded sensors alone (3x noise, 10% dropouts), kill, hang, silent bug, corrupt bus, kill/hang/bug each combined with degraded sensors, and a double fault (primary hangs and the monitor fails over; 3 s later the backup now in command is killed) with clean and with degraded sensors. The double fault was run on five of the seven architectures (not on the two "minus" variants). 10 trials per cell, QNX 8.0 in QEMU. Full per-cell tables with 95% Wilson intervals: [`docs/ablation-results.md`](docs/ablation-results.md). Raw rows: `results/qnx/results.csv`. Reproduce: `scripts/experiment.sh`, then `tools/analyze.py`.

| Architecture | Landed, 70 single-fault trials | Landed, 20 double-fault trials | Landed, 20 no-fault trials |
|---|---|---|---|
| naive | 0 | 0 | 20 |
| + RT scheduling only | 0 | 0 | 20 |
| + supervisor restart | 20 (kill only) | 0 | 20 |
| + independent backup and monitor (no restart) | 70 | 0 | 19 |
| full architecture | 70 | 20 | 19 |
| full, estimator removed | 69 | not run | 18 |
| full, CRC/sequence checks removed | 60 | not run | 19 |

What the data supports:
- Real-time scheduling alone did not rescue a single faulted flight. Its value here is that the monitor and supervisor keep running on time.
- A supervisor restart fixes a dead process (kill) but not a hang, a silent bug or a corrupt bus.
- The independent backup with the monitor is the layer that rescues hang, silent bug and corrupt-bus faults, including with degraded sensors.
- Redundancy needs both layers: when a second fault hit the backup after it took over, the backup-plus-monitor architecture without a supervisor landed 0 of 20, while the full architecture (the supervisor restarted the backup within about 11 ms) landed 20 of 20.
- CRC and sequence checks matter: with them the corrupt-bus fault was caught about 58 ms after injection and 10 of 10 flights landed; without them the monitor noticed only after the vehicle left its safety envelope (median 6.6 s) and 0 of 10 landed.
- Median recovery: kill 11 ms (supervisor restart) or 58 ms (monitor failover); hang 56-58 ms; corrupt bus 58 ms; silent bug about 1.56 s (the time for the vehicle to leave its safety envelope).
- The CRC checks cost about 34 us of the roughly 82 us sensor-to-command loop in this setup, and the estimator about 0.3 us of compute per tick (virtual time).

What it does not show, and limits:
- For single faults the supervisor restart did not improve landing outcomes once the backup was present; its value shows only in the double-fault test. A second fault in the backup in command is tested in the compound-fault section below. We did not test simultaneous faults or more than two faults.
- Differences of one or two flights (for example 10/10 against 9/10 or 8/10) are inside the 95% intervals at 10 trials per cell. We do not claim the estimator improves landing rate. Its measured benefit is lower estimation error on the host test (`test/est_error.c`), not a landing-rate difference.
- In the no-fault, degraded-sensor cell the primary-only architectures landed 10 of 10 while the architectures with the monitor and backup landed 9 of 10 (8 of 10 without the estimator). We checked the raw rows: it is not a monitor false alarm (no failover happened in any of those flights). The crashed flight, trial 7, touched down at 4.01 m/s against the 4.0 m/s soft-landing limit; the primary-only architectures landed the same scenario at 3.12 m/s. The primary's mean touchdown speed is already about 3.1-3.4 m/s, so the margin to the limit is thin and 3x noise pushes an occasional flight over it. The noise draws also differ between architectures with and without the monitor (the monitor's sensor reads consume random numbers from the same generator), so this scenario did not see identical noise in every architecture. We treat it as a thin-landing-margin limit of the primary controller under heavy noise, not as an architecture defect.
- Times are QEMU virtual-clock times (one emulated nanosecond per instruction), not hardware latency. Single machine. Sensor noise values are illustrative.
- **A silent harmful command from the backup is not survivable on the booster.** The monitor supervises the heartbeat and command validity of whichever controller is in command, but the booster monitor keeps its state envelope disarmed after takeover and the booster has no safe state, so the `dbug` compound fault crashed all 20 booster flights. A third channel would be needed. Tested backup faults are killed, hung, non-finite and harmful, 10 trials per cell.
- **HOLD is not demonstrated.** The instrument plant implements a HOLD command (`plant_safe_cmd`), but `plant_safe_action` never selects it: an envelope violation requests RETRACT, and a lost heartbeat or non-finite command requests the backup. The safe stops in the results are RETRACT.
- Shared memory (`shared_t` in `src/touchdown.c`) carries telemetry, the injected fault code and the process-id handshake; the control path is message passing. The cross-process flags, handshakes and counters (landed, active, safe, the two fault slots, process ids, restart count, tick counter, reject and dropout counters) and the simulated clock that schedules fault injection and stamps events (`sim_t_us`) are accessed with atomic builtins, and a fault slot is taken and cleared in one atomic exchange. The remaining fields (the telemetry copy of the whole plant state shown on the console and dashboard, worst-case timing maxima, event text) are plain `volatile` data with a single writer and no locks, so a telemetry snapshot read while the sim is updating it can mix two ticks. We do not claim the whole program is race-free.

## When the recovery mechanism itself fails (compound faults)

The first version of the monitor stopped checking the controller once the backup had taken over, so a second fault in the backup was tested only as a kill. The monitor now supervises **whichever controller is in command** (heartbeat age over 50 ms, non-finite command). If the backup in command fails, the monitor kills it and the supervisor restarts it; with no supervisor, the plant decides (`plant_backup_failed_action`: the instrument retracts, the booster has no safe state). Four compound faults were run on QNX 8.0 in QEMU (`scripts/backup_faults.sh`): the primary hangs, the monitor fails over, and 3 s later the backup in command is killed (`double`), hangs (`dhang`), sends non-finite commands (`dnan`) or sends harmful but finite commands (`dbug`). 10 trials per cell, clean sensors, the same paired scenarios as the ablation (160 trials in `results/qnx-backup-faults/`; per-cell tables in [`docs/backup-faults.md`](docs/backup-faults.md)).

| Second fault, 3 s after the primary hangs | Booster: backup + monitor, no supervisor | Booster: full | Instrument: backup + monitor, no supervisor | Instrument: full |
|---|---|---|---|---|
| backup killed (`double`) | 0 of 10 landed | 10 of 10 landed | 10 no harm (1 completed, 9 safe stops) | 10 of 10 completed |
| backup hangs (`dhang`) | 0 of 10 | 10 of 10 | 10 no harm (1 completed, 9 safe stops) | 10 of 10 completed |
| backup sends non-finite commands (`dnan`) | 0 of 10 | 10 of 10 | 10 no harm (1 completed, 9 safe stops) | 10 of 10 completed |
| backup sends harmful finite commands (`dbug`) | 0 of 10 | **0 of 10** | 10 no harm (1 completed, 9 safe stops) | 10 no harm (1 completed, 9 safe stops) |

- Median time from the second fault to the first recovery action (virtual time): supervisor restart 6 to 8 ms after a kill, 52 ms for a hang (the 50 ms heartbeat limit), 12 ms for non-finite commands (the next monitor poll). Without a supervisor the instrument retracts after the same detection times.
- On the instrument, one trial per cell (fault at 7.41 s) finished before the second fault could fire, so those cells show 9 of 10 trials that received it (the `2nd fault fired` column). In those 9 the full architecture completed 9 of 9 for `double`, `dhang` and `dnan`, and the no-supervisor architecture ended in 9 safe stops.
- **What it cannot do:** a silent harmful command from the backup (`dbug`) crashed all 20 booster flights, in both architectures (touchdown 66 to 157 m/s). The booster has no safe state and its monitor does not keep the state envelope armed after takeover, so with two controllers and no vote there is nothing left to fall back on. A third channel would be needed. On the instrument the envelope is armed after takeover and the retract finished with no tissue damage, but the median detection time was about 0.46 s and the peak force reached 3.48 N, above the monitor's 3.4 N limit and below the 5.0 N damage limit.
- After the change, 240 trials of the published cells with the monitor (`rt_backup` and `qnx`; none, kill, hang, bug, corrupt, double; clean sensors) were re-run on both plants and compared with the committed CSVs (`tools/compare_runs.py`): outcomes and restart counts are identical except the instrument `rt_backup` double-fault cell, where 2 of 10 trials changed from COMPLETED to SAFE_STOP (the monitor now sees the dead backup and retracts instead of letting a stale command run on). That cell is now 1 completed and 9 safe stops, no harm in 10 of 10; the original CSV rows are unchanged, and the re-run is in `results/qnx-backup-faults/`.
- Limits: 10 trials per cell; only these four backup faults; no third fault, no fault in the monitor itself.

## Resource manager: the hardware as device files

`rocket_rm` is a QNX resource manager that serves two device nodes. A read of `/dev/rocket/imu` returns one sensor packet (noisy, may drop out, with sequence number, timestamp and CRC-32). A write to `/dev/rocket/gimbal` takes a CRC-sealed command packet, or plain text such as `0.6 0.01` from the shell. `devctl` returns counters and ground truth, and resets the descent. The plant advances lazily to the current time on every request, so the manager needs no thread or timer. `rocket_ctl` is an ordinary client that uses only `open`, `read`, `write` and `devctl`.

**Input validation.** A CRC proves the bytes arrived intact, not that the numbers make sense: a correctly sealed NaN passes the CRC, and `b_clamp(NaN)` returns NaN, which would poison the physics. So `gimbal_write()` also rejects non-finite values, throttle outside [0,1], gimbal outside the plant limit, and a timestamp more than 100 ms old or 50 ms in the future. The text form must be exactly two finite in-range numbers with nothing after them. `DCMD_ROCKET_RESET` rejects non-finite or out-of-range start conditions. A rejected packet does not consume its sequence number. `rocket_ctl` applies the matching checks to every sensor read (sequence, timestamp, finite values). Timestamps are compared against bounds rather than subtracted, so extreme values such as `INT64_MIN` cannot overflow. The `selftest` sends 10 sealed-bad packets (including `INT64_MIN` and `INT64_MAX` timestamps), 7 bad text commands and 5 bad resets, then checks that the plant state is still finite.

Run on QNX 8.0 in QEMU (`sh /tmp/rm_demo.sh`, VM booted with `vm.bat icount`):
```
c-w--w--w-  1 root root 0, 1 gimbal          (write-only node)
cr--r--r--  1 root root 0, 1 imu             (read-only node)
write good packet  : accepted
write corrupt pkt  : rejected, as it should be (errno 77 Bad message)
write stale seq    : rejected, as it should be
write NaN throttle : rejected, as it should be       (CRC-sealed; also NaN gimbal, inf, 1.5, -0.2, 0.3 rad, stale, future, INT64_MIN and INT64_MAX timestamps)
text "nan 0" / "0.5 inf" / "2.0 0.0" / "0.5 0.0 junk" / "0.5" / "abc def" / "0.5 0.9": all rejected
write good seq 3   : accepted (the rejects above did not consume it)
devctl bad reset 0..4 : all rejected
devctl state       : imu_reads=1 gimbal_writes=3 crc_rejects=1 stale_rejects=5 range_rejects=10
plant state finite : yes, nothing leaked into the physics
SELFTEST PASSED
RESULT LANDED via /dev/rocket/*  t=22.38 vz=-2.98 vx=-1.85 x=8.5  imu_reads=2251 gimbal_writes=2251 crc_rejects=0 dropouts_seen=21 bad_reads=0 worst_loop_us=79
```
Limits: this is a separate demonstration; the fault-injection experiments above still use the message-passing path between `sim` and the controllers. The resource manager runs at `SCHED_FIFO` priority 40 on a fixed-priority channel and drops all process abilities after attaching; if either step (or the fixed-priority channel) fails, it refuses to start rather than serve in a weaker state (the demo prints `SCHED_FIFO priority 40`, `fixed-priority channel`, `privileges dropped`; `pidin` shows `40f`). It was not benchmarked against the old default-priority version under CPU load. Timings are virtual-clock times in QEMU.

## Sensor realism, estimator and packet integrity

- **Noisy sensors.** The sim does not hand controllers the exact state. `src/noise.h` adds Gaussian noise (altitude 0.4 m, vertical speed 0.1 m/s, lateral 0.6 m, tilt 0.002 rad, gyro 0.003 rad/s), a drifting gyro bias and 1% packet dropouts. These values are illustrative, not from a real sensor datasheet.
- **Estimator.** `src/estimator.h` is a fixed-gain two-state filter per axis (the steady-state form of a constant-velocity Kalman filter). Each controller and the monitor run their own instance and coast on a missing packet. On the host test (`test/est_error.c`) it cuts altitude error from 0.41 m to 0.17 m, lateral from 0.60 m to 0.25 m and tilt from 0.0020 to 0.0012 rad; speed error stays at about 0.09 m/s.
- **Packet integrity.** Every message carries a sequence number (started from the clock so a restarted process stays monotonic), a monotonic timestamp and a CRC-32 over the whole struct (`src/pkt.h`). The sim drops commands with a bad CRC or a stale sequence; clients reject bad or stale replies.
- **`corrupt` fault.** Flips a bit in the primary's outgoing commands after the CRC is sealed (a bus or memory fault). The sim drops them, the primary's heartbeat goes stale and the monitor fails over to the backup.
- **Timing metrics.** Worst-case time of one estimator plus control computation, worst-case sensor-to-command loop time, worst sim tick time, and the age of the backup's command at the moment of failover are printed in each RESULT line and shown on the dashboard. All are virtual-time in QEMU, not hardware numbers.

## Repository layout

```
src/        touchdown.c (main program, written against plant.h), touchdown_inst.c (same program built for the instrument plant), plant.h / plant_booster.h / instrument.h (the plant interface and the two plants), rocket_rm.c / rocket_ctl.c / rocket_dev.h (resource manager and client), ipc.h (QNX message passing + host stand-in), booster.h (physics + controllers),
            noise.h (sensor model), estimator.h, pkt.h (CRC-32, RNG),
            flight1.c, jitter.c, tcp_hello.c (earlier experiments)
web/        index.html (dashboard)
scripts/    matrix.sh, trials.sh, experiment.sh, trace.sh (run inside the VM), step1.sh (flight1 test)
results/    qnx/results.csv (booster ablation, 730 trials), qnx-instrument/results.csv (instrument ablation, 450 trials), qnx-backup-faults/ (compound faults, 160 trials, and the regression re-runs); QNX only
test/       host-side physics/controller tests
tools/      trace_summary.py, analyze.py (ablation statistics)
docs/       timing-results.md, trace-kill-recovery.md, ablation-results.md, ablation-results-instrument.md, design-plant-interface.md, codelab.md
*.bat       Windows helpers: qnxshell, build, deploy, vm, prepare, trace_*, step1_prepare
```

## AI assistance disclosure

This project was developed with the help of an AI assistant (Claude by Anthropic) for design discussion, code drafting, and debugging.
The author ran every build and test on QNX 8.0 themselves, made the project decisions, and is responsible for the submission.

## Limitations

- Planar (2-D) booster physics, a one-axis instrument model, and simplified actuators in both. Starts and fault times are randomised within a fixed range, always the same descent profile family.
- Two controllers cannot vote: the monitor decides from a vehicle-state safety envelope, which a production system would back with a third channel.
- Telemetry for the dashboard still uses POSIX shared memory (written by the sim, read after the run); the control path itself uses message passing.
- The leak fault checks its own 64 MB budget rather than relying on a system out-of-memory kill.
- The comparison depends on the chosen faults and on the sensor noise values (illustrative, not from a datasheet). The ablation shows which layers matter for these faults, not that the design is safe in general. No claim is made about certification (ISO 26262, DO-178C, IEC 62304 or similar).

## License

MIT, see `LICENSE`.
