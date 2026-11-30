#!/bin/sh
# Fault-resilience ablation experiment, run inside the QNX VM (boot with: vm.bat icount).
#   sh /tmp/experiment.sh [TRIALS] [MODE ...]
# Default 10 trials per cell, all modes. Rows are appended to /tmp/results.csv after every cell, so you
# can stop at any time (Ctrl+C) and keep what finished. Every cell uses the same random scenarios
# (same seed), so modes are compared on identical starting conditions and fault times.
N=${1:-10}
[ $# -gt 0 ] && shift
MODES=${*:-"naive rt rt_sup rt_backup qnx qnx_noest qnx_nocrc"}
chmod +x /tmp/touchdown
# condition = fault:noise_scale:dropout_probability  (override with the CONDS environment variable)
CONDS=${CONDS:-"none:1:0.01 none:3:0.10 kill:1:0.01 hang:1:0.01 bug:1:0.01 corrupt:1:0.01 kill:3:0.10 hang:3:0.10 bug:3:0.10"}
OUT=/tmp/results.csv
[ -f $OUT ] || echo "mode,fault,noise_scale,dropout_p,trial,fault_at_s,x0,z0,vz0,outcome,touchdown_vz,restarts,recovery_ms,max_jitter_us,jitter_misses,wcet_us,loop_us,crc_rejects,dropouts" > $OUT
echo "experiment: $N trials per cell, modes: $MODES"
uname -a
for m in $MODES; do
  for c in $CONDS; do
    f=${c%%:*}; r=${c#*:}; ns=${r%%:*}; dp=${r#*:}
    rm -rf /data/var/dumper/*
    TD_NOISE=$ns TD_DROPOUT=$dp /tmp/touchdown bench $m $f $N > /tmp/cell.txt 2>&1
    grep '^CSV,' /tmp/cell.txt | sed 's/^CSV,//' >> $OUT
    grep '^SUMMARY' /tmp/cell.txt
  done
done
rm -rf /data/var/dumper/*
echo "done. rows: $(wc -l < $OUT)   file: $OUT"
