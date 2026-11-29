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
Sim-loop max interval jitter: qnx 3.3 to 4.2 us with 0 misses; naive about 4.6 ms with 6 to 24 misses per run. Monitor detection: 50 ms for a hang, about 0.7 s for a leak (until the process aborts), 1.5 s for the silent bug.

Host-side controller comparison (`test/ctrl_sweep.c`, 300 random starts, x within 150 m, height 1000 to 1800 m): primary landed 253, backup landed 287.

Notes:
- The first hang test froze the VM: a hung primary spinning at real-time priority 52 starved the backup (51) and the supervisor
  (40) on the single CPU. Fix: the monitor (priority 56) kills a primary whose heartbeat stops, the backup runs above the primary (53)
  and the supervisor was raised to 57. This is a real consequence of fixed-priority scheduling.
- Failover latency (monitor): heartbeat loss is declared after 50 ms of no heartbeat; supervisor restart after a kill took about 10 ms.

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
