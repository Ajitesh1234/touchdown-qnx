#!/bin/sh
# Compound faults, both plants: the primary hangs and the monitor fails over to the backup; 3 s later the backup in command
# fails too. Run inside the QNX VM booted with the virtual clock (vm.bat icount):
#   sh /tmp/backup_faults.sh [TRIALS]          default 10 trials per cell
# Cells: modes rt_backup (no supervisor) and qnx (full) x faults double (backup killed), dhang (backup hangs), dnan (backup sends
# non-finite commands), dbug (backup sends harmful but finite commands), clean sensors, same paired scenarios as the ablation.
# Writes /tmp/bf_booster.csv and /tmp/bf_instrument.csv (get_results_bf.bat copies them out; boot with plain vm.bat for that).
N=${1:-10}
C="double:1:0.01 dhang:1:0.01 dnan:1:0.01 dbug:1:0.01"
rm -f /tmp/bf_booster.csv /tmp/bf_instrument.csv
BIN=/tmp/touchdown      OUT=/tmp/bf_booster.csv    CONDS="$C" sh /tmp/experiment.sh $N rt_backup qnx
BIN=/tmp/touchdown_inst OUT=/tmp/bf_instrument.csv CONDS="$C" sh /tmp/experiment.sh $N rt_backup qnx
