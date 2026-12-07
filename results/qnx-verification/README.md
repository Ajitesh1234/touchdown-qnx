# QNX 8.0 runtime evidence

`final-build-run-2026-12-06.txt` is the unedited terminal output of one session in the QNX 8.0 VM (QEMU 11.1.0, booted with `vm.bat icount`), run on the build made from the final source (`src/touchdown.c` blob e16c964d, `src/rocket_rm.c` blob 0400d42a). It is a session transcript, not a processed result.

| What it shows | Where in the file |
|---|---|
| QNX 8.0.0 running in the VM (`uname -a`) | line 3 |
| Resource manager starts at SCHED_FIFO 40 on a fixed-priority channel and drops all abilities (`rocket_rm: SCHED_FIFO priority 40`, `fixed-priority channel`, `privileges dropped`) | lines 4 to 7 |
| Device nodes with their modes: `/dev/rocket/gimbal` write-only, `/dev/rocket/imu` read-only | lines 9 to 11 |
| `pidin` shows the resource manager at `40f RECEIVE` | line 14 |
| Self-test: read, write, corrupt, stale, NaN, inf, range, timestamp, bad text, bad reset; `devctl` state counters; `SELFTEST PASSED` | lines 15 to 46 |
| Full landing flown through `/dev/rocket/*` with plain `read` and `write` | lines 50 to 56 |
| Regression re-run, booster then instrument: 12 cells each, 10 trials per cell (summary lines) | lines 59 to 88 |
| Booster smoke test: `touchdown qnx kill 8` landed, supervisor restart event | lines 89 to 137 |
| Instrument smoke test: `touchdown_inst qnx hang 5` completed on the backup after failover | lines 138 to 163 |

Build: the binaries in this session were built with `build.bat` (qcc) in a `qnxshell.bat` window; a build error would have stopped the run, but the compiler output itself is not captured here.

Not in this file: `touchdown naive kill 8` and `touchdown_inst qnx bug 5` were observed on the previous build (naive crash 45.2 m/s; instrument safe stop with RETRACT at t=5.73). They are re-run on the final build when the demonstration video is recorded.
