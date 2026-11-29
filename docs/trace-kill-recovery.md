# Kernel trace of a process kill and recovery (QNX 8.0)

The QNX kernel's own record (captured with `tracelogger`, printed with `traceprinter`) of Touchdown losing its primary flight
controller and the supervisor replacing it. Educational simulation, virtual time in QEMU `-icount` (see `timing-results.md`).

## How it was captured

```
tracelogger -w -F 1 -k 64 -b 256 -s 12 -f /tmp/td.kev &     # inside the QNX VM (scripts/trace.sh)
/tmp/touchdown qnx kill 4                                    # kill the primary controller at 4 s sim time
traceprinter -f trace\td.kev > trace\td.txt                  # on the host
python tools/trace_summary.py trace/td.txt                   # this excerpt
```

The mission landed (`RESULT LANDED ... restarts=1 sim_max_jitter_us=5.4 sim_misses=0`).

## Kill and recovery, from the kernel trace

Times are relative to the SIGKILL signal event. The trace cycle counter runs at about 1 GHz (`TRACE_CYCLES_PER_SEC:: 999999900`), so 1 cycle is about 1 ns.

| Time | Kernel event | Meaning |
|---|---|---|
| +0.000 ms | `SIGNAL` si_signo 9 (sender pid 786457) | The chaos process sends SIGKILL to the primary controller (pid 786454) |
| +0.003 ms | `THDESTROY` pid 786454 | Kernel starts destroying the primary's thread |
| +0.549 ms | `THDEAD` pid 786454 | Primary controller is dead, 0.55 ms after the signal |
| +10.914 ms | `PROCDESTROY` pid 786454 (ppid 786452) | Supervisor reaps it (its 10 ms poll) |
| +10.925 ms | `PROCCREATE` pid 790550 (ppid 786452) | Supervisor starts the replacement controller, 11 ms after the kill |
| +11.223 ms | `PROCCREATE_NAME` pid 790550 | The new process is the `touchdown` binary again |

Process roles were inferred from creation order and priorities (786452 supervisor, 786453 sim, 786454 primary, 786455 backup,
786456 monitor, 786457 chaos).

## Priorities seen by the kernel

`THRUNNING` events show the priorities the processes actually ran at (each starts at an inherited value, then sets its own):

| Role | pid | Priorities seen |
|---|---|---|
| supervisor | 786452 | 10 (before setup), 57 |
| sim (plant) | 786453 | 60 |
| primary | 786454 | 52 |
| backup | 786455 | 53 |
| monitor | 786456 | 56 |
| chaos | 786457 | 10 |
| replacement primary | 790550 | 57 at fork, then 52 |

This matches the design (plant 60, supervisor 57, monitor 56, backup 53, primary 52, injected faults at ordinary priority 10).
