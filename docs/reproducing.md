# Reproducing the results

## Environment used for every published QNX result
- QNX Software Development Platform 8.0, target x86_64, compiler `qcc -Vgcc_ntox86_64`; image built with `mkqnximage` (type qemu, 1 GB RAM).
- QEMU 11.1.0 on Windows, TCG, one CPU, **virtual clock**: `vm.bat icount` adds `-icount shift=0,sleep=off`. Results from a VM booted without it are invalid for timing (jitter of about 17 ms and spurious misses).
- The disk is booted as a raw file (`-drive file=output/disk-qemu,format=raw`).
- Boot with `vm.bat icount`, run the scripts from `/tmp` in the VM. Windows `.bat` files run only in a Windows cmd window; builds run in a window opened with `qnxshell.bat`.

## Experiment design
- Scenarios: random, **seed 12345**, the same scenarios for every mode and fault (paired comparison). The seed is set in `bench` mode in `src/touchdown.c`; the scenario ranges are in `plant_bench_scenario()` of each plant header.
  - Booster (`src/plant_booster.h`): start x -100 to 100 m, start altitude 1200 to 1800 m, start vertical speed -100 to -60 m/s, fault time 4.0 s plus up to 8.0 s.
  - Instrument (`src/instrument.h`): surface at 21 to 27 mm, tissue stiffness 0.20 to 0.28 N/mm, start 0 to 2 mm, fault time 3.0 s plus up to 5.0 s.
- Conditions are written `fault:noise_scale:dropout_probability` (for example `kill:3:0.10`); the program reads `TD_NOISE` and `TD_DROPOUT`. Sensor noise values are illustrative.
- 10 trials per cell. Statistics: Wilson 95% intervals (`tools/analyze.py`).

## Commands (VM `#` prompt unless stated)
| Study | Command | Raw output |
|---|---|---|
| Booster ablation (11 conditions, 7 architectures) | `CONDS="none:1:0.01 none:3:0.10 kill:1:0.01 hang:1:0.01 bug:1:0.01 corrupt:1:0.01 kill:3:0.10 hang:3:0.10 bug:3:0.10 double:1:0.01 double:3:0.10" sh /tmp/experiment.sh 10` | `/tmp/results.csv`, copied by `get_results.bat` (Windows cmd) to `results/qnx/results.csv` |
| Instrument ablation (9 conditions, 5 architectures) | see the README, "Build and run" (`BIN=/tmp/touchdown_inst OUT=/tmp/results_inst.csv CONDS=... sh /tmp/experiment.sh 10 naive rt rt_sup rt_backup qnx`) | `get_results_inst.bat` to `results/qnx-instrument/results.csv` |
| Compound faults | `sh /tmp/backup_faults.sh` | `get_results_bf.bat` to `results/qnx-backup-faults/{booster,instrument}.csv` |
| Regression re-run after the monitor change | `sh /tmp/regression.sh` | `/tmp/reg_booster.csv`, `/tmp/reg_instrument.csv`, committed as `regression-*.csv` |

Processed results (Windows or Linux, Python): `python tools/analyze.py results/qnx/results.csv docs/ablation-results.md` and the same for the instrument CSV; `python tools/compare_runs.py` compares a re-run with a committed CSV.

## Trial counts
| Study | Trials | Where |
|---|---|---|
| Booster ablation | 730 unique trials (750 CSV rows) | `results/qnx/results.csv` |
| Instrument ablation | 450 | `results/qnx-instrument/results.csv` |
| Compound faults | 160 (80 per plant) | `results/qnx-backup-faults/booster.csv`, `instrument.csv` |
| **Principal trials** | **1,340** | |
| Regression re-run (reported separately) | 240 | `results/qnx-backup-faults/regression-*.csv` |

## Duplicate rows
In the booster CSV the `rt_sup` double-fault cells (noise 1.00 / dropout 0.010 and 3.00 / 0.100) were run twice, which gives 20 repeated trial keys. All 20 repeated trials have identical outcomes and restart counts; only timing fields and touchdown speed differ. The original CSV is unchanged; both copies of every repeated key are in `results/qnx/repeated-trial-rows.csv`, and `tools/analyze.py` keeps the first row of each key and says so in the data note of `docs/ablation-results.md`.

## Raw versus processed
Raw rows: `results/**/*.csv` (never edited to fit a story). Processed tables: `docs/ablation-results*.md` and `docs/backup-faults*.md`. Outcome counts, recovery times and trial counts in the README come from those tables. Results that disagree with the original design intent are kept and stated (booster `dbug`, the instrument `rt_backup` double-fault change from 3 completed and 7 safe stops to 1 and 9).

## What is not reproducible exactly
Outcomes (landed, crashed, safe stop) reproduced exactly across re-runs. Timing fields and touchdown speeds vary a little from run to run even on the virtual clock, and the speed of a naive crash varies widely (11 to 162 m/s across the logged naive-kill trials).
