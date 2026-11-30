#!/bin/sh
# Repeat trials: each trial uses a random start position/speed and a random fault time (4 to 12 s).
# Prints one SUMMARY line per fault (landed/crashed counts, recovery-latency min/median/max in ms of
# simulated time) plus any trial that did not land. Takes a few minutes.
# Boot with:  vm.bat icount   log in as root, then:  sh /tmp/trials.sh
chmod +x /tmp/touchdown
echo "=== TRIALS REPORT BEGIN ==="
uname -a
df -h /data | tail -1
for f in kill segv hang leak hog bug corrupt; do
  rm -rf /data/var/dumper/*
  /tmp/touchdown bench qnx $f 10 > /tmp/bench.txt 2>&1
  grep -E "SUMMARY|CRASHED|TIMEOUT" /tmp/bench.txt
done
for f in kill segv bug corrupt; do
  rm -rf /data/var/dumper/*
  /tmp/touchdown bench naive $f 5 > /tmp/bench.txt 2>&1
  grep -E "SUMMARY" /tmp/bench.txt
done
df -h /data | tail -1
rm -rf /data/var/dumper/*
echo "=== TRIALS REPORT END ==="
