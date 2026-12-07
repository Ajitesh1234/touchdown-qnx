# Timing and fault results on QNX 8.0

Educational reference only. Not a certified safety system.
All numbers are virtual-time measurements from QEMU software emulation (see "How to read these numbers").

## Setup

- Host: Windows, QNX Software Development Platform 8.0 (`qcc`, target `gcc_ntox86_64`)
- Target: QNX 8.0 x86_64 image built with `mkqnximage`, run in QEMU 11.1.0
- QEMU: software emulation (`-accel tcg`), 1 CPU, 1 GB RAM
- Clock: `-icount shift=0,sleep=off` (virtual clock driven by instruction count)

## 1. Real-time priority vs default priority (`src/jitter.c`)

A QNX timer (`timer_create`) delivers a 1 kHz pulse (`SIGEV_PULSE_INIT`) to a channel (`ChannelCreate`); the loop blocks in
`MsgReceivePulse` and timestamps each wake-up. Jitter is `|measured interval - 1 ms|`. A miss is jitter greater than half a period.
Optional CPU-hog threads at default priority compete for the CPU.
Commands: `build.bat jitter`, `deploy.bat jitter`, `vm.bat icount`, then `/tmp/jitter 1000 5 rt 0` etc.

| Run | Loop thread | Avg jitter | p99 | Max | Misses |
|---|---|---|---|---|---|
| Real-time, no load | FIFO, priority 50 | 0.0 us | 1.0 us | 1.5 us | 0 |
| Real-time, 2 CPU hogs | FIFO, priority 50 | 0.0 us | 1.0 us | 1.5 us | 0 |
| Normal, 2 CPU hogs | RR, priority 10 | 1750.3 us | 6994.0 us | 14993.6 us | 4899 |

(1000 Hz, 5 s, 4,899 samples after warm-up.) A longer repeat (20 s, real-time, with a small web server running) gave
max 2.5 to 2.6 us and 0 misses in two runs.

## 2. Booster landing loop under the same scheduling (`src/flight1.c`)

Physics plus landing controller in one process on the 1 kHz loop, 22 s of simulated descent.

| Run | Loop thread | Max jitter | Misses | Outcome |
|---|---|---|---|---|
| `rt 0` | FIFO 50 | 2.0 us | 0 | Landed, 3.19 m/s |
| `rt 2` (2 CPU hogs) | FIFO 50 | 2.8 us | 0 | Landed, 3.19 m/s |
| `normal 2` (2 CPU hogs) | other, priority 10 | 14,988 us | 22,245 | Landed, 3.19 m/s |

Result on QNX matched the host-side (Linux) test of the same code exactly. Observation: timing jitter alone did not crash the
landing, because the controller is slow and tolerant (on the host it still lands with the controller updating only every 250 ms,
`test/lag_host.c`). So the visible consequence in the demo comes from process faults, not from jitter alone; jitter stays as measured evidence.

## 3. Multi-process fault matrix (`src/touchdown.c`, `scripts/step2.sh`)

Fault injected 8 s into the descent. `qnx` = real-time priorities + safety monitor + supervisor. `naive` = same code, no priorities, no monitor, no restarts.

| Fault | qnx | naive |
|---|---|---|
| none | Landed, 3.19 m/s | Landed, 3.19 m/s |
| kill (SIGKILL of the primary controller) | Landed (supervisor restarts it) | Crashed, 63.2 m/s |
| segv (NULL write) | Landed (supervisor restarts it) | Crashed, 63.2 m/s |
| hang (infinite loop) | Landed (monitor fails over to backup and kills the primary; supervisor restarts it) | not run |
| leak (allocates until a 64 MB self-imposed budget, then abort) | Landed (failover, restart) | not run |
| hog (4 CPU-spinning processes at default priority) | Landed | not run (starves the sim; run capped at 60 virtual s) |
| bug (primary keeps running but commands zero thrust) | Landed (monitor's safety envelope trips 1.5 s later, switches to backup) | Crashed, 145.6 m/s |

Second run (independent backup, interval-jitter metric), `scripts/step2.sh`, 11 cases:
qnx none/kill/segv/hang/leak/hog/bug all LANDED (hang, leak and bug finished on the backup controller); naive none LANDED, naive kill/segv CRASHED (63.2 m/s), naive bug CRASHED (145.6 m/s).
Sim-loop max interval jitter: qnx 3.3 to 4.2 us with 0 misses; naive about 4.6 ms with 6 to 40 misses per run (it varies; 40 in the latest run on the final build). Monitor detection: 50 ms for a hang, about 0.7 s for a leak (until the process aborts), 1.5 s for the silent bug.

Host-side controller comparison (`test/ctrl_sweep.c`, 300 random starts, x within 150 m, height 1000 to 1800 m): primary landed 253, backup landed 287.

Notes:
- The first hang test froze the VM: a hung primary spinning at real-time priority 52 starved the backup (51) and the supervisor
  (40) on the single CPU. Fix: the monitor (priority 56) kills a primary whose heartbeat stops, the backup runs above the primary (53)
  and the supervisor was raised to 57. This is a real consequence of fixed-priority scheduling.
- Failover latency (monitor): heartbeat loss is declared after 50 ms of no heartbeat; supervisor restart after a kill took about 10 ms.

## 3b. Message-passing rewrite (control path on QNX native IPC)

The same 11-case matrix was re-run after moving the control path to `MsgSend`/`MsgReceive`/`MsgReply` with the 1 kHz tick as a timer pulse
on the same channel. Outcomes are identical to section 3: qnx all LANDED (hang and bug finished on the backup), naive kill/segv/bug CRASHED
(63.2, 63.2, 145.6 m/s). qnx max sim-loop interval jitter 3.3 to 4.2 us with 0 misses; naive about 4.6 ms.
A first run of this matrix lost two cases to a full disk: deliberate segv/abort crashes left core dumps in `/data/var/dumper`
(57 MB on a 63 MB data partition). Fixed by setting `RLIMIT_CORE` to 0 in the controllers and clearing the folder between cases.

## 3c. Repeat trials on QNX (`scripts/trials.sh`, `touchdown bench`)

Each trial uses a random start (x +-100 m, altitude 1200-1800 m, descent 60-100 m/s) and a random fault time (4-12 s of simulated time).
Same random seed every run, so the set of trials is reproducible. QNX 8.0 in QEMU with `-icount`.

| Mode | Fault | Trials | Landed | Crashed | Recovery ms (min / median / max) | Worst sim jitter |
|---|---|---|---|---|---|---|
| QNX | kill | 10 | 10 | 0 | 11 / 11 / 11 | 3.4 us |
| QNX | segv | 10 | 10 | 0 | 11 / 11 / 11 | 3.8 us |
| QNX | hang | 10 | 10 | 0 | 52 / 57 / 59 | 3.9 us |
| QNX | leak | 10 | 10 | 0 | 649 / 660 / 660 | 3.7 us |
| QNX | hog | 10 | 10 | 0 | n/a (no recovery needed) | 3.8 us |
| QNX | silent bug | 10 | 10 | 0 | 1025 / 1577 / 1776 | 3.9 us |
| Naive | kill | 5 | 0 | 5 | none | 4649 us |
| Naive | segv | 5 | 0 | 5 | none | 4646 us |
| Naive | silent bug | 5 | 0 | 5 | none | 4628 us |

**Recovery** is the simulated time from the injected fault to the first recovery action: the supervisor restarting a dead process
(kill, segv, leak) or the monitor switching to the backup (hang, bug). It is not the time to a good landing.

How to read the rows:
- kill/segv: 11 ms is the supervisor poll plus restart. The restarted primary resumes control; the flight stays on the primary.
- hang: about 50 ms is the heartbeat-timeout threshold (50 ms) plus a few ms. The monitor, running above the hung task, kills it and the backup takes over.
- leak: about 660 ms is how long the leaking process takes to hit its 64 MB budget and abort. That is the process dying of its own fault, not fast detection. A leak-rate detector would be faster; we have not built one.
- hog: a runaway ordinary-priority task never disturbed the real-time loop, so there was nothing to recover from. The row shows isolation, not recovery.
- silent bug: 1-1.8 s is how long the vehicle takes to leave the safety envelope after the controller starts commanding zero thrust. The monitor catches a fault that no process-level check can see, at the cost of this delay. 10 of 10 trials still landed on the backup.

Limits: 10 trials per fault is a small sample, so min/max are indicative, not statistics. All times are virtual (QEMU `-icount`), not hardware latency. One run of one machine.
Naive worst jitter of about 4.6 ms is the same loop without real-time priorities; we measured it but did not investigate the exact scheduler cause.

## 3d. With sensor noise, estimator, CRC and the `corrupt` fault (13-case matrix and 10-trial runs on QNX)

Same QNX 8.0 / QEMU `-icount` setup. Controllers now fly on noisy, sometimes missing sensor data through the estimator, and every message is CRC-checked.

- **Matrix (13 cases, `scripts/matrix.sh`):** every QNX case landed (none, kill, segv, hang, leak, hog, bug, corrupt). Naive crashed on kill, segv, bug and corrupt.
  In that earlier run naive crash speeds were 38.4 m/s (kill, segv, corrupt) and 145.6 m/s (bug); the speed varies from run to run (45.1 m/s for `naive kill 8` on the final build).
- **Trials (`scripts/trials.sh`):** QNX landed 70 of 70 (10 per fault, 7 faults). Naive crashed 20 of 20 (5 each on kill, segv, bug, corrupt).

| Fault (QNX, 10 trials) | Landed | Recovery ms (min / median / max) |
|---|---|---|
| kill | 10/10 | 8 / 11 / 11 |
| segv | 10/10 | 8 / 11 / 11 |
| hang | 10/10 | 52 / 57 / 59 |
| leak | 10/10 | 649 / 660 / 660 |
| hog | 10/10 | n/a |
| silent bug | 10/10 | 1024 / 1592 / 1789 |
| corrupt (bad CRC on primary commands) | 10/10 | 51 / 57 / 59 |

`corrupt`: the sim dropped the corrupted packets (5 rejected before the monitor switched over), the primary's heartbeat went stale, and the monitor switched to the backup after about 50 ms. In naive mode the same corruption was rejected 1223 times and the vehicle crashed.

**New timing metrics (virtual time).** Worst-case estimator plus control computation per tick: 0.7 us (3.1 us in the leak and bug runs). Worst sensor-to-command loop (read, compute, send, acknowledged): about 80 us in QNX mode, 160-370 us in naive mode.
Worst sim tick: under 4 us. Age of the backup's last command when the monitor switched: 10 ms, one control period.
Caveat: with `-icount shift=0` the virtual clock advances one nanosecond per executed instruction, so these figures count instructions in the emulated CPU. They show relative cost and ordering, not real CPU time or hardware latency.
Sensor dropouts per mission were about 50 to 145 depending on how long the flight lasted (1% of packets).

## 4. Dashboard A/B run (kill at 8 s, interval-jitter metric)

| | qnx | naive |
|---|---|---|
| Outcome | Landed, 3.2 m/s | Crashed, 63.2 m/s |
| Restarts | 1 | 0 |
| Sim-loop max interval jitter | 3.4 us | 4,622 us |
| Sim-loop misses (>500 us) | 0 | 720 |

An earlier version of the sim loop reported "lateness against the ideal schedule"; some runs showed a constant offset on every tick
(22,144 "misses" with a max of under 1 ms). That was a measurement artifact, so the metric was changed to interval jitter, as in `jitter.c`.

## How to read these numbers

- They are virtual-time measurements inside an emulator. They show how the QNX scheduler treats real-time-priority processes versus
  default-priority ones. They are not hardware latency figures.
- Single runs on one laptop so far; repeat before quoting.

## Pacing experiment (virtual clock vs. wall clock)

- `-icount shift=0,sleep=off`: a 20 s test finished in about 2 s of wall time, because virtual time runs ahead of the wall clock while the guest is idle.
- `-icount shift=0,sleep=on,align=on`: QEMU repeatedly warned the guest was late (up to about 48 s); idle real-time runs showed millisecond jitter again.
  Working interpretation: when the guest idles, virtual time follows host timers and host noise returns.
- Decision: measure and demo with `sleep=off`; the dashboard replays a recorded flight from virtual timestamps.

## Findings along the way

1. **Host timer noise.** With QEMU on Windows using the host clock, a requested 1 kHz loop effectively ran at about 80 to 200 Hz with
   millisecond jitter, and real-time priority made no visible difference. The `-icount` virtual clock removed that noise.
2. **Priority was silently lost on pulse receipt.** `pidin` showed the loop thread at priority 10 although 50 had been requested.
   Creating the channel with `_NTO_CHF_FIXED_PRIORITY` and giving the pulse an explicit priority fixed it. The programs print the priority they actually ran at.
3. **Networking in this setup.** SSH needed `Ciphers=aes128-ctr` and `MACs=hmac-sha2-256` to avoid a "Corrupted MAC" error, and SSH connections
   dropped in `-icount` mode. Files are copied in a normal boot; tests run in `-icount` mode. HTTP works in both.
4. **Disk corruption.** Running a second QEMU on the same disk, or closing the VM window instead of Ctrl+A X, corrupted the image
   (`Can't mount /boot`). Rebuilt with `mkqnximage --clean` and `--build`.
