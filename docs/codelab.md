# Codelab: build a fault-tolerant real-time control loop on QNX 8.0 (in QEMU)

**What you build:** a simulated vertical-landing rocket booster whose flight computer survives crashes, hangs, silent logic bugs and corrupted messages, and a way to *measure* which design layer saves the flight. Everything runs on QNX 8.0 inside QEMU on a normal PC. No hardware needed.

**What you learn on QNX 8.0:**
1. How real-time priorities change timing (measured, not assumed).
2. QNX native message passing: `ChannelCreate`, `ConnectAttach`, `MsgSend`, `MsgReceive`, `MsgReply`, timer pulses, and the `_NTO_CHF_FIXED_PRIORITY` pitfall.
3. Process isolation and supervision with `fork` / `waitpid`.
4. Why a hung high-priority task starves a one-CPU system, and how a higher-priority monitor fixes it.
5. Independent (dissimilar) redundancy and a vehicle safety envelope that catches bugs no process check can see.
6. Message integrity with sequence numbers and CRC-32.
7. A QNX resource manager that presents hardware as `/dev/...` files.
8. Kernel evidence with `tracelogger` and a reproducible ablation experiment.
9. How to swap the plant: the same supervisory architecture, tested against a second simulated plant model, with the plant deciding what the safe response is.

Estimated time: 2 to 3 hours (our estimate; we have not timed a first-time reader). Level: you can read C and use a command line.

> Educational simulation only. This is not flight software and not a certified safety system. All timings are **virtual-clock** timings from QEMU emulation, not hardware latency (see Step 0).

Every step ends with a **Check**: the output you should see. These outputs were captured on QNX 8.0 in QEMU 11.1.0 (Windows host), and the numbers you get will differ slightly.

---

## Step 0. Set up

**You need:** a Windows PC (8 GB RAM is enough), QNX Software Development Platform 8.0 with the `qcc` compiler, and QEMU. The QNX shell scripts here are Windows `.bat` files; the same commands work from any QNX SDP shell with small path changes.

1. Install QNX SDP 8.0 from QNX and QEMU (we used QEMU 11.1.0).
2. Build a QNX 8.0 x86_64 QEMU image with `mkqnximage` (see QNX's documentation for your SDP). Enable networking and SSH so you can copy files in. We used the default development image; its `root` password on that image was `root`.
3. Get the project: `git clone https://github.com/Ajitesh1234/touchdown-qnx` and open `qnxshell.bat` (edit the three paths at its top to match your install). It opens a prompt with `qcc` and QEMU ready.
4. Read `vm.bat`: it is one `qemu-system-x86_64` command, software emulation (`-accel tcg`), 1 CPU, 1 GB RAM, with SSH forwarded to `localhost:2222` and port 8080 forwarded for the dashboard.

**Two ways to boot:**

| Command | When to use |
|---|---|
| `vm.bat` | Normal boot. Use for copying files with `scp`. |
| `vm.bat icount` | Adds `-icount shift=0,sleep=off`: the virtual clock advances one nanosecond per executed instruction, independent of the host's load. Use for all timing experiments so host noise does not pollute them. |

**Quit the VM only with Ctrl+A, release, then X.** Closing the window can corrupt the disk image. If a boot ever prints `Can't mount /boot`, delete and rebuild the image (`mkqnximage --clean` then `mkqnximage --build`).

`scp`/`ssh` to this image needed `-o Ciphers=aes128-ctr -o MACs=hmac-sha2-256` in our setup; the scripts in the repo already include that.

5. Files you copy in with `scp` land in `/tmp` **without the execute bit**. (On this image `/tmp` is a link to `/data/var/tmp` on the VM disk, so copied files survive a normal reboot, but they are gone if you rebuild the image with `mkqnximage --clean`.) After copying (`prepare.bat` does it), run at the VM `#` prompt:
```
chmod +x /tmp/touchdown /tmp/rocket_rm /tmp/rocket_ctl
```

**Check:** after `vm.bat` you see `Startup complete` and a `#` prompt.

---

## Step 1. Real-time priority versus default priority

*Source: `src/jitter.c`.* A QNX timer delivers a 1 kHz *pulse* to a channel; a loop blocks in `MsgReceivePulse` and timestamps each wake-up. Jitter is `|measured interval − 1 ms|`.

Build and run (from the `qnxshell.bat` prompt, then the VM):
```
build.bat jitter
deploy.bat jitter
vm.bat icount                        (in the VM:)   /tmp/jitter 1000 5 rt 0
                                                     /tmp/jitter 1000 5 rt 2
                                                     /tmp/jitter 1000 5 normal 2
```
The last argument is the number of CPU-hog threads at default priority that compete with the loop.

**Check (our measurements):**

| Run | Loop thread | Avg jitter | Max jitter | Misses (>0.5 ms) |
|---|---|---|---|---|
| real-time, no load | FIFO, priority 50 | 0.0 µs | 1.5 µs | 0 |
| real-time, 2 hogs | FIFO, priority 50 | 0.0 µs | 1.5 µs | 0 |
| normal, 2 hogs | round-robin, priority 10 | 1750 µs | 14,994 µs | 4899 |

**What to take away:** priorities are not a style choice. With the loop at real-time priority, two CPU hogs changed nothing; at default priority the same loop missed its deadline thousands of times. Keep this habit: *measure*, do not assume.

---

## Step 2. Native message passing, and a priority trap

*Source: `src/ipc.h` (QNX part), `role_sim` in `src/touchdown.c`.*

The design: one process, `sim`, owns the vehicle state and is the only writer of it. Controllers do not touch that state; they send it messages. The kernel serialises every request, so there is no shared-memory race in the control path.

```c
/* server (sim) */
ipc_chid = ChannelCreate(_NTO_CHF_FIXED_PRIORITY);
int self = ConnectAttach(0, 0, ipc_chid, _NTO_SIDE_CHANNEL, 0);
SIGEV_PULSE_INIT(&ev, self, prio, IPC_PULSE_CODE, 0);       /* 1 kHz tick arrives as a pulse ... */
timer_create(CLOCK_MONOTONIC, &ev, &ipc_timer);              /* ... on the same channel as client messages */
for (;;) { rcvid = MsgReceive(ipc_chid, buf, n, NULL);  /* pulse: step physics; message: handle + MsgReply */ }

/* client (controller) */
coid = ConnectAttach(0, server_pid, chid, _NTO_SIDE_CHANNEL, 0);
MsgSend(coid, &request, sizeof request, &reply, sizeof reply);
```

**The trap we hit:** without `_NTO_CHF_FIXED_PRIORITY`, a thread that receives a message takes on the *sender's* priority. Our controllers run at priority 52; the plant loop at 60. We saw the real-time loop silently running at priority **10** because it inherited from a low-priority sender. The flag makes the receiver keep its own priority. This is a real QNX feature with two edges: priority inheritance is helpful when you want it, and surprising when you do not.

**Check:** with the program running, `pidin` shows the threads at their intended priorities. In our kernel trace the plant ran at 60, the monitor at 56, the backup at 53 and the primary at 52 (`docs/trace-kill-recovery.md`).

---

## Step 3. Processes and a supervisor

*Source: `run_mission` in `src/touchdown.c`.* Each role (sim, primary controller, backup controller, monitor, chaos injector) is its own process, created with `fork`. The parent is also the **supervisor**: it loops on `waitpid(-1, ..., WNOHANG)` every 10 ms and restarts any role that died.

Why processes? A crash inside one cannot corrupt another's memory. That is a QNX microkernel habit: small isolated processes you can restart.

Run it (VM booted with `vm.bat icount`; the program was copied in by `prepare.bat`):
```
/tmp/touchdown qnx kill 8        # kill the primary controller 8 s into the descent
/tmp/touchdown naive kill 8      # same fault; no priorities, no supervisor, no backup
```
**Check:**
```
RESULT LANDED  mode=qnx   fault=kill ... restarts=1
  event t=  8.00  CHAOS: inject kill
  event t=  8.01  SUPERVISOR: primary died (signal 9), restarted
RESULT CRASHED mode=naive fault=kill ... vz=-45.2
  event t=  8.02  primary died (signal 9), nothing restarts it
```
The supervised flight landed; the naive flight crashed (45 m/s in our latest run; the exact speed varies from run to run). In the kernel trace the replacement process started **11 ms** after the kill (see Step 8).

---

## Step 4. A hung task starves a one-CPU system

A crash is easy to see. A *hang* is worse: the process is alive, so `waitpid` reports nothing, and a hung task at a high real-time priority never lets lower-priority work run.

```
/tmp/touchdown qnx hang 8
```
We do two things:
- The **monitor** (priority 56) polls the plant by message and reads how old the primary's last command is. If it is older than 50 ms, the monitor tells the plant to take commands from the **backup** controller and `SIGKILL`s the primary.
- The backup runs at 53, *above* the primary at 52, so a runaway primary cannot starve it.

**Check:**
```
RESULT LANDED mode=qnx fault=hang ... ctl=backup restarts=1
  event t=  8.01  CHAOS: inject hang
  event t=  8.06  MONITOR: primary heartbeat lost (>50 ms) -> switched to backup, killing primary
  event t=  8.06  SUPERVISOR: primary died (signal 9), restarted
```
Failover came about 50-59 ms after the fault in 10 of 10 randomised trials (min/median/max 52/57/59 ms of simulated time). That is the 50 ms threshold plus a few milliseconds; you tune it against how fast your system needs to react.

---

## Step 5. Independent redundancy and a safety envelope

A second copy of the same code would repeat the same bug. So the backup is a **different design**: the primary follows a braking-curve velocity profile; the backup ignites from an energy-based stop-height rule. Neither shares code or tuning.

A *silent* bug is the hard case: the controller keeps running, keeps sending finite numbers, and commands zero thrust. No heartbeat check can see it. The monitor therefore also checks the **vehicle**, not the process: a safety envelope (`envelope_check` in `src/booster.h`):
- climbing when it should be descending,
- tilt beyond 0.5 rad,
- needing more deceleration than the engine can give (`v² / 2h > 9.5 m/s²` while sinking over 20 m/s).

```
/tmp/touchdown qnx bug 8
```
**Check:**
```
RESULT LANDED mode=qnx fault=bug ... ctl=backup
  event t=  8.01  CHAOS: inject bug
  event t=  9.51  MONITOR: vehicle outside safety envelope (cannot stop in time) -> switched to backup, killing primary
```
The cost is visible: the envelope noticed after about 1.5 s (median 1.56 s over 10 trials), because the vehicle needs time to *become* unsafe. Naive mode crashed at 145 m/s. Honest limit: the 1.5 s delay is a property of this vehicle and these thresholds, and the backup landed more softly (about 1.7 m/s) than the primary (about 3.1 m/s) in our runs.

---

## Step 6. Message integrity: sequence numbers and CRC-32

Every request and reply carries a sequence number, a monotonic timestamp and a CRC-32 over the whole struct (`src/pkt.h`, `req_crc` / `rep_crc` in `src/touchdown.c`). The plant rejects a command with a bad CRC or a sequence number that is not newer than the last one from that sender. A restarted process begins its sequence from the clock, so it stays monotonic.

The `corrupt` fault flips a high bit in the primary's outgoing command *after* the CRC is sealed (a bus or memory fault). That bit turns a normal throttle into a huge value that clamps to full thrust.

```
/tmp/touchdown qnx corrupt 8
```
**Check:**
```
RESULT LANDED mode=qnx fault=corrupt ... crc_rejects=5
  event t=  8.01  SIM: bad CRC / stale sequence on primary packet, dropped
  event t=  8.06  MONITOR: primary heartbeat lost (>50 ms) -> switched to backup, killing primary
```
The packets are dropped, the primary's heartbeat goes stale, and the monitor fails over in about 58 ms. We ran the same fault with the check disabled (the `qnx_nocrc` mode): the vehicle climbed under full thrust and the monitor noticed only after it left the safety envelope, a median of 6.6 s later, and **0 of 10** flights landed. With the check: **10 of 10**.

---

## Step 7. A resource manager: hardware as device files

*Source: `src/rocket_rm.c`, `src/rocket_dev.h`, `src/rocket_ctl.c`.* On QNX a driver is usually a **resource manager**: a process that registers a path in the namespace and answers `open`/`read`/`write`/`devctl`. Ours serves `/dev/rocket/imu` (read-only sensors) and `/dev/rocket/gimbal` (write-only actuators):

```c
dpp = dispatch_create();
iofunc_func_init(_RESMGR_CONNECT_NFUNCS, &connect_funcs, _RESMGR_IO_NFUNCS, &imu_funcs);
imu_funcs.read = imu_read;  imu_funcs.devctl = rocket_devctl;      /* a separate table per node */
iofunc_attr_init(&imu_attr, S_IFCHR | 0444, NULL, NULL);           /* read-only node */
resmgr_attach(dpp, &attr, "/dev/rocket/imu", _FTYPE_ANY, 0, &connect_funcs, &imu_funcs, &imu_attr);
for (;;) { ctp = dispatch_block(ctp); dispatch_handler(ctp); }
```
A read handler fills a packet and returns it with `SETIOV` / `_RESMGR_NPARTS(1)`; a write handler pulls the data with `resmgr_msgread`, checks the CRC, and returns `EBADMSG` for bad or stale packets. `devctl` carries typed commands (`DCMD_ROCKET_GET_STATE`, `DCMD_ROCKET_RESET`). The client uses only the standard POSIX calls.

**Two QNX hardening lessons from this driver.** (1) Setting `SCHED_FIFO` 40 on the process was not enough: with the default `dispatch_create()` channel a resource-manager thread adopts the *sender's* priority, and `pidin` showed priority 10 (the shell's). We create the channel ourselves with `ChannelCreate(_NTO_CHF_FIXED_PRIORITY | ...)` and pass it to `dispatch_create_channel`; `pidin` then shows `40f`. Measure with `pidin`, do not assume. (2) After `resmgr_attach` the process needs no privileged operation, so it calls `procmgr_ability(0, PROCMGR_ADN_ROOT | PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK | PROCMGR_AID_EOL)`, which denies every ability and locks that choice. If either step fails, the manager exits instead of serving in a weaker state. The selftest and the landing run unchanged afterwards.

```
sh /tmp/rm_demo.sh
```
**Check (our run):**
```
c-w--w--w-  1 root root 0, 1 gimbal
cr--r--r--  1 root root 0, 1 imu
write corrupt pkt  : rejected, as it should be (errno 77 Bad message)
write stale seq    : rejected, as it should be
SELFTEST PASSED
RESULT LANDED via /dev/rocket/*  t=22.38 vz=-2.98 ... crc_rejects=0 dropouts_seen=21 bad_reads=0 worst_loop_us=81
```
You can also drive the hardware from the shell: `echo "0.6 0.01" > /dev/rocket/gimbal`. Reading the write-only node is refused.

---

## Step 8. Evidence: trace the kill and recovery

Do not just *say* the supervisor restarted the process in 11 ms: ask the kernel. `scripts/trace.sh` runs `tracelogger` while a kill happens; on the host, `traceprinter` and `tools/trace_summary.py` turn the log into a timeline.

**Check (from our run, times relative to the SIGKILL):**

| Time | Kernel event | Meaning |
|---|---|---|
| +0.000 ms | `SIGNAL` 9 | Chaos process kills the primary |
| +0.549 ms | `THDEAD` | The primary is dead 0.55 ms after the signal |
| +10.925 ms | `PROCCREATE` | The supervisor starts a replacement, 11 ms after the kill |

---

## Step 9. Find out which layer actually matters (ablation)

A design with six mechanisms invites the question: *which one saved the flight?* We built seven versions, each adding one layer, and flew them on identical random scenarios (`scripts/experiment.sh`, `tools/analyze.py`):

`naive` → `rt` (real-time priorities) → `rt_sup` (+ supervisor restart) → `rt_backup` (+ backup and monitor) → `qnx` (full) and two *minus* variants: `qnx_noest` (no estimator) and `qnx_nocrc` (no CRC checks).

```
sh /tmp/experiment.sh 10 naive qnx                       # 10 trials per cell; rows go to /tmp/results.csv
python tools\analyze.py results\qnx\results.csv docs\ablation-results.md     # on the PC
```
**Check (our 730 QNX trials, summarised):**

| Architecture | Landed, 70 single-fault trials | Landed, 20 double-fault trials |
|---|---|---|
| naive | 0 | 0 |
| + real-time priorities | 0 | 0 |
| + supervisor restart | 20 (kill only) | 0 |
| + backup and monitor | 70 | 0 |
| full | 70 | 20 |
| full, no CRC checks | 60 | not run |

Read this table carefully, because it is the lesson of the codelab:
- Real-time priorities alone rescued **no** faulted flight. Timing discipline is necessary, but it is not redundancy.
- The backup and monitor rescued hang, silent-bug and corrupt-bus faults.
- A **double fault** (the primary hangs, then the backup in command is killed 3 s later) is survived only when the supervisor can restart the backup: 20 of 20, against 0 of 20 without it. Each layer matters for a different failure.

**Be honest about what the numbers do not show:** 10 trials per cell is small (0 of 10 and 10 of 10 have clearly separate 95% intervals, but 9 of 10 against 10 of 10 does not); times are virtual-clock times; the sensor noise values are illustrative, not from a datasheet. The repo's `README.md` states these limits in the same place as the results. Do the same in your own work.

---

## Step 10. Swap the plant: the same architecture against a second plant

Everything so far flew a booster. The architecture (roles, priorities, message passing, CRC, supervisor, monitor, backup, fault injection) is written against a small plant interface in `src/plant.h`, so we can run **one supervisory architecture against two simulated plant models**. The second plant is a single-axis surgical instrument tip inserted into a block of compliant tissue (`src/instrument.h`). It is illustrative and educational only: the tissue parameters are not measured, and it is not a medical device.

**1. Look at the swap.** The whole second program is three lines (`src/touchdown_inst.c`):

```
#define PLANT_INSTRUMENT
#include "touchdown.c"
```

`plant.h` includes `plant_booster.h` by default and `instrument.h` when `PLANT_INSTRUMENT` is defined. A plant supplies the physics, the sensors, two separately written controllers, a safety envelope and its own definition of the safe response. Read the comment block at the top of `src/plant.h`: it lists everything a plant must provide.

**2. Build it** (Windows, in a window opened by `qnxshell.bat`, from the repo folder):

```
build.bat touchdown_inst -lm -lsocket
```

Copy it into the VM with `prepare.bat` (it builds and copies both programs), then at the **QNX VM shell** (the `#` prompt):

```
chmod +x /tmp/touchdown_inst
/tmp/touchdown_inst naive hang 5
/tmp/touchdown_inst qnx hang 5
/tmp/touchdown_inst qnx bug 5
```

The arguments are the same as for the booster: mode, fault, and the second at which the fault is injected. The last line of each run starts with `RESULT` and gives the outcome (`COMPLETED`, `SAFE_STOP` or `DAMAGE`), the simulated time, the controller in command and the number of restarts.

**3. Understand the one idea that changes.** The monitor decides **when** the system is unsafe: heartbeat older than 50 ms, a non-finite command, or the vehicle state leaving its envelope. It never compares the controllers' commands. The plant decides **what** the safe response is:

| Plant | Safe response when the monitor trips | Why |
|---|---|---|
| Booster | `PSA_BACKUP`: hand over to the backup controller | There is no safe state in mid-air; the only option is to keep flying. |
| Instrument, force or depth envelope violated | `PSA_RETRACT`: back the tip out until it is 1 mm clear of the tissue, then stop | A safe state exists, so a retracted tip is a valid end of the run. |
| Instrument, heartbeat lost or non-finite command | `PSA_BACKUP`: the backup controller takes over | Same as the booster: a better controller, not a stop. |

The plant also implements a `PSA_HOLD` command (zero speed), but nothing in `plant_safe_action` selects it yet, so this step does not demonstrate it. Adding a trigger for it and testing it is a good exercise.

A second plant setting matters too: `PLANT_MONITOR_ALWAYS` is 0 for the booster and 1 for the instrument, so on the instrument the envelope stays armed even after the backup has taken over. That is why a second fault is still handled there.

**Check.** One run per case, fault injected at 5.0 s, recorded on QNX 8.0 in QEMU 11.1.0 (the recordings embedded in `web/index.html`; peak force is in newtons, depth in millimetres, times are QEMU virtual-clock times). The outcome and the numbers you get will differ slightly, but the outcomes should match:

| Fault | naive | full architecture (`qnx`) |
|---|---|---|
| `hang` | DAMAGE (peak force 3.7 N, depth 15.0 mm) | COMPLETED at t = 10.38 s, backup in command, 1 restart, peak force 1.39 N |
| `bug` (silent full-speed forward) | DAMAGE (peak force 4.1 N, depth 15.01 mm) | SAFE_STOP at t = 10.69 s, peak force 2.56 N, depth 9.81 mm; the envelope tripped, the tip was never completed but never damaged tissue |
| `double` | DAMAGE (peak force 3.7 N) | COMPLETED at t = 10.39 s, backup in command, 2 restarts, peak force 1.39 N |

**Now the ablation, on the second plant.** Run the same experiment on the instrument build (it uses the `BIN`, `OUT` and `CONDS` variables at the top of `scripts/experiment.sh`), copy the rows out with `get_results_inst.bat` (Windows, with the VM booted by plain `vm.bat`), and summarise them on the PC:

```
python tools\analyze.py results\qnx-instrument\results.csv docs\ablation-results-instrument.md
```

Our 450 QNX trials (10 per cell), counting **no harm** = completed + safe stop:

| Condition | naive and + real-time priorities | + backup and monitor | full |
|---|---|---|---|
| no fault, and with degraded sensors | 10/10 | 10/10 | 10/10 |
| `kill` | 0/10 | 10/10 | 10/10 |
| `hang`, `corrupt` | 0/10 | 10/10 (10 completed) | 10/10 (10 completed) |
| `bug` (and with degraded sensors) | 0/10 | 10/10 (all safe stops) | 10/10 (all safe stops) |
| `double` | 0/10 | 10/10 (1 completed, 9 safe stops; re-run after the monitor change, first run 3 and 7) | 10/10 (10 completed) |

What this shows, and what it does not:

- When the backup fails too: the monitor supervises whichever controller is in command, so a backup that hangs (`dhang`), sends non-finite commands (`dnan`) or is killed (`double`) is replaced by a restarted one (full architecture) or, on the instrument without a supervisor, followed by a retract. The booster, with no safe state, crashed 0 of 10 without a supervisor. A silent harmful backup (`dbug`) crashed every booster flight: see `docs/backup-faults.md`.
- Real-time priorities alone saved **0 of 60** single-fault trials, exactly as on the booster. Timing discipline is necessary, but it is not redundancy.
- A silent bug was never *completed*, but all 20 runs (with and without degraded sensors) did no harm: the monitor tripped the force or depth envelope and the plant's safe action finished. The median time from injection to the safe action was about 0.67 s of virtual time.
- **The contrast to remember:** on the booster, the backup-plus-monitor version saved 0 of 20 double-fault flights; on the instrument, the same layers gave 10 of 10 no-harm. The difference is the plant: a safe state exists, and the monitor stays armed after the takeover. The architecture is the same; what the plant allows is not.
- 10 trials per cell is small, the tissue and sensor numbers are illustrative, and nothing here is a statement about a real medical system.

---

## Troubleshooting (things that cost us time)

| Symptom | Cause and fix |
|---|---|
| `Can't mount /boot`, `/system`, `/data` at boot | Disk image corrupted (two QEMUs on one disk, or the window was closed). Kill QEMU, `mkqnximage --clean`, `mkqnximage --build`. |
| `scp` says `Failure`; results files missing | The 63 MB data disk is full. Deliberate crashes leave core dumps in `/data/var/dumper`. We set `RLIMIT_CORE` to 0 in the controllers and clear that folder between runs. |
| `scp` does not work | You booted with `icount`. Copy files with a normal `vm.bat` boot. |
| `ksh: /tmp/touchdown: cannot execute - Permission denied` | `scp` drops the execute bit. In the VM run `chmod +x /tmp/touchdown` (and the same for `rocket_rm`, `rocket_ctl`). |
| `ksh: touchdown: cannot execute - No such file or directory` | The file is not in your current directory (run it as `/tmp/touchdown`), or the disk image was just rebuilt and is empty (copy the files in again with `prepare.bat`), or the disk did not mount (see the first row). |
| `'mkqnximage' is not recognized` | You are in a plain Windows prompt. Open `qnxshell.bat` (or run `qnxsdp-env.bat` first) so the QNX tools are on the path. |
| Real-time loop runs at the wrong priority | Missing `_NTO_CHF_FIXED_PRIORITY` (Step 2). Check with `pidin`. |
| System freezes when a task spins | A hung real-time task starves everything below it on one CPU. Put the monitor above it (Step 4). |
| `ksh: python: cannot execute` | You typed a PC command at the VM's `#` prompt. The analysis script runs on the PC. |

## Exercises

1. The `dnan` fault makes the *backup* return `NaN`. Add the same fault for the *primary* (hint: `F_NANCMD` already exists; the primary reads `S->inject`). Which mechanism catches it first, and how fast?
2. Raise the heartbeat threshold from 50 ms to 200 ms. What happens to hang recovery and to landing success?
3. The resource manager already runs at `SCHED_FIFO` 40 on a fixed-priority channel. Start CPU hogs at priority 10, measure the read-to-write loop (`worst_loop_us`), then build a copy with the default `dispatch_create()` channel and compare. (We did not benchmark that comparison.)
4. Restrict `chaos` so it cannot send signals to the monitor, using QNX process abilities (`procmgr_ability`). (The resource manager already drops all abilities after attaching; we have not done this for `chaos`.)
5. Add a third plant (for example a drone altitude hold) by implementing the interface in `src/plant.h` and a new header, then re-run the ablation. Which layers still matter, and what is that plant's safe response?

## Where to go next

- Project and results: <https://github.com/Ajitesh1234/touchdown-qnx>
- QNX documentation: message passing (`MsgSend`, `MsgReceive`), resource managers (`resmgr_attach`), tracing (`tracelogger`), `mkqnximage`.
