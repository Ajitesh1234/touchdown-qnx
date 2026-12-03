#!/bin/sh
# Regression check after a change to the monitor: re-run the published single- and double-fault cells for the two modes that
# contain the monitor, then compare with the committed CSVs on the PC (tools/compare_runs.py). Run inside the QNX VM booted
# with the virtual clock (vm.bat icount):   sh /tmp/regression.sh [TRIALS]      default 10
# Writes /tmp/reg_booster.csv and /tmp/reg_instrument.csv (get_results_bf.bat copies them out).
N=${1:-10}
C="none:1:0.01 kill:1:0.01 hang:1:0.01 bug:1:0.01 corrupt:1:0.01 double:1:0.01"
rm -f /tmp/reg_booster.csv /tmp/reg_instrument.csv
BIN=/tmp/touchdown      OUT=/tmp/reg_booster.csv    CONDS="$C" sh /tmp/experiment.sh $N rt_backup qnx
BIN=/tmp/touchdown_inst OUT=/tmp/reg_instrument.csv CONDS="$C" sh /tmp/experiment.sh $N rt_backup qnx
