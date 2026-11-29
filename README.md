# Touchdown

A simulated vertical-landing rocket booster flight computer, built on **QNX 8.0** and run entirely in QEMU.
It lands a booster, then deliberately breaks itself (killed process, crash, hang, memory leak, CPU hogs) to show what QNX's
real-time scheduler, process isolation and restart-friendly design do for you. The same program is also run in a **Naive**
mode with none of that protection, and the two flights are replayed side by side in a web dashboard.

> **Educational simulation. Not flight software, not certified, not for any real vehicle.**

## What you see

Same code, same fault, same moment (a `kill` of the flight controller 8 s into the descent):

| | QNX mode | Naive mode |
|---|---|---|
| Outcome | Soft landing, 3.2 m/s | Crash, 63.2 m/s |
| Recovery | Supervisor restarted the controller 10 ms after the kill | Nothing restarts it; last command is held |
| Sim-loop timing jitter (max) | 3.4 us, 0 misses | 4,622 us, 720 misses |

(Virtual-time measurements from an emulator; see "Honest measurements" below.)

## Where QNX is used

| QNX feature | Where | Why it matters here |
|---|---|---|
| Real-time priorities, `SCHED_FIFO` (`pthread_setschedparam`) | `src/touchdown.c` `set_sched`, `rt_prio` | Plant 60, supervisor 57, monitor 56, backup 53, primary 52. Faults run at ordinary priority 10. |
| Priority discipline for a runaway task | monitor kills a hung primary | A hung real-time task starves everything below it on one CPU. We hit this in testing: the supervisor and backup were starved until the monitor (higher priority) killed it. |
| Channels, pulses, timers (`ChannelCreate`, `SIGEV_PULSE_INIT`, `timer_create`) | `src/flight1.c`, `src/jitter.c` | 1 kHz periodic loop. `_NTO_CHF_FIXED_PRIORITY` stops the receiver silently dropping to priority 10 (found with `pidin`). |
| Process isolation + `fork`/`waitpid` supervision | `src/touchdown.c` | Each role is its own process; a crash cannot corrupt another. Supervisor restarts dead roles. |
| POSIX shared memory (`shm_open`/`mmap`) | `src/touchdown.c` | Low-latency state sharing between isolated processes. |
| `mlockall` | `rt_prio` | Keeps real-time processes' memory resident. |
| `slog2info`, `pidin` | used during development | Verifying actual priorities and system state. |

Kernel evidence: a `tracelogger` capture of a kill and recovery is analysed in `docs/trace-kill-recovery.md` (kill to dead thread 0.55 ms, replacement process started 11 ms after the kill, priorities confirmed).
Planned: QNX native message passing for the control path, restricted process privileges.

## Architecture

```
                 +-----------+   commands    +--------------------+
  chaos -------> |  primary  |-------------->|                    |
 (kill/segv/     +-----------+  slot 0       |       sim          |  1 kHz plant
  hang/leak/hog) +-----------+   slot 1      | (booster physics)  |  records samples
                 |  backup   |-------------->|                    |
                 +-----------+               +--------------------+
                       ^  heartbeats                  |
 supervisor (parent) --+--- restarts dead roles       | shared memory
 monitor --------------+--- switches to backup,      v
                           kills a hung primary    web server -> dashboard (browser)
```

- `sim`: planar booster model at 1 kHz (altitude, drift, tilt, gimbal, throttle limits, fuel).
- `primary` / `backup`: 100 Hz landing controllers with **different designs**. The primary tracks a braking-speed curve; the backup is energy-based (stop-height ignition, feed-forward on the required deceleration, time-to-go lateral guidance) and shares no code with the primary.
- `monitor`: watches the primary's heartbeat (>50 ms stale = failure), command sanity, and a **vehicle safety envelope** (climbing, excessive tilt, or needing more deceleration than is safely available, judged from vehicle state only), then fails over to the backup and kills the faulty primary.
- `supervisor`: restarts any dead controller or monitor.
- `chaos`: injects `kill`, `segv`, `hang`, `leak`, `hog` and `bug` (a silent logic bug: the primary keeps running and heartbeating but commands zero thrust) at a chosen time.
- `touchdown serve`: small HTTP server that runs a mission on request and returns the recorded flight as JSON.
- `booster.h`: portable physics and controller, also compiled and tested on a normal PC (`test/`).

**Naive mode** is the same binary with: no real-time priorities, no monitor, no restarts.

## Results so far (QNX 8.0 in QEMU, `-icount` virtual clock)

Fault matrix from `scripts/step2.sh` (11 cases, all as designed): with `qnx`, kill, segv, hang, leak, hog and bug all end in a landing. With `naive`, kill and segv end
in a crash at 63 m/s, and the silent `bug` ends in a crash at 146 m/s. Timing in `qnx` runs: max sim-loop interval jitter 3.3 to 4.2 us, 0 misses; `naive` runs: about 4.6 ms. Full 1 kHz timer loop, real-time priority 50 with CPU hogs: max jitter 1.5 us, 0 misses; the same loop at
default priority: about 15 ms max jitter and every deadline missed (`docs/timing-results.md`).

## Honest measurements

- Everything runs in QEMU software emulation (no hardware acceleration was available), using QEMU's `-icount` virtual clock for repeatable timing.
  Numbers are **virtual-time** results that show how the QNX scheduler treats priorities. They are **not** hardware latency figures.
- Timing from a plain QEMU clock on Windows was dominated by host timer noise, which is why `-icount` is used (details in `docs/timing-results.md`).
- Single machine, a small number of runs so far.
- The dashboard replays a recorded flight at real-time speed; the VM itself runs the mission faster than wall-clock.

## Build and run

Tested with: **QNX Software Development Platform 8.0** on Windows, target `x86_64` (`qcc -Vgcc_ntox86_64`), **QEMU 11.1.0** (TCG), image built with `mkqnximage`.

1. Open a QNX shell: `qnxshell.bat` (edit the paths at its top if your install differs).
2. Build: `build.bat touchdown -lm -lsocket`
3. Boot the VM and copy files: `step3_prepare.bat` (builds, boots `vm.bat`, copies `build\touchdown` and `web\index.html` with scp; password `root` on the dev image).
4. Quit that VM (Ctrl+A then X), then boot with the virtual clock: `vm.bat icount`
5. In the VM: `/tmp/touchdown serve 8080 /tmp/index.html`
6. On your PC open `http://localhost:8080`, choose a fault, press **Run A/B**.

Command-line runs without the dashboard: `/tmp/touchdown qnx kill 8`, `/tmp/touchdown naive kill 8` (mode, fault, injection time in simulated seconds).
`scripts/step2.sh` runs the whole fault matrix.

Host-side tests (normal PC, gcc, no QNX needed): `gcc -O2 -o sim_host test/sim_host.c -lm && ./sim_host`; `test/ctrl_sweep.c` compares the two controllers on 300 random starts (primary landed 253, backup 287; both tuned on different sets); `test/env_test.c` checks the safety envelope (0 false alarms in 300 healthy flights, 98 of 100 landings after a silent zero-thrust bug).

## Repository layout

```
src/        booster.h, touchdown.c (main program), flight1.c, jitter.c, tcp_hello.c
web/        index.html (dashboard)
scripts/    step1.sh, step2.sh (run inside the VM)
test/       host-side physics/controller tests
docs/       timing-results.md and other notes
*.bat       Windows helpers: qnxshell, build, deploy, vm, step*_prepare
```

## AI assistance disclosure

This project was developed with the help of an AI assistant (Claude by Anthropic) for design discussion, code drafting, and debugging.
The author ran every build and test on QNX 8.0 themselves, made the project decisions, and is responsible for the submission.

## Limitations

- Planar (2-D) physics, simplified actuators, a single fixed mission profile.
- Two controllers cannot vote: the monitor decides from a vehicle-state safety envelope, which a production system would back with a third channel.
- Control and telemetry still go through POSIX shared memory; moving the critical path to QNX native message passing is planned.
- The leak fault checks its own 64 MB budget rather than relying on a system out-of-memory kill.
- Naive-versus-QNX comparison depends on the chosen faults; it is a demonstration of the scheduling and recovery features, not a statistical benchmark.

## License

MIT, see `LICENSE`.
