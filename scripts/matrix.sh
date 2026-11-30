#!/bin/sh
# Fault matrix: runs 11 Touchdown missions inside the QNX VM and prints a compact report.
# Boot with:  vm.bat icount   log in as root, then:  sh /tmp/matrix.sh
chmod +x /tmp/touchdown
echo "=== MATRIX REPORT BEGIN ==="
uname -a
rm -rf /data/var/dumper/*
df -h /data | tail -1
for args in "qnx none" "naive none" "qnx kill" "naive kill" "qnx segv" "naive segv" "qnx hang" "qnx leak" "qnx hog" "qnx bug" "naive bug" "qnx corrupt" "naive corrupt"; do
  rm -rf /data/var/dumper/*
  echo "--- touchdown $args 8"
  /tmp/touchdown $args 8 > /tmp/out.txt 2>&1
  echo "exit code: $?"
  grep -E "RESULT|event" /tmp/out.txt
  pidin 2>/dev/null | grep -c touchdown | sed 's/^/leftover touchdown processes: /'
done
df -h /data | tail -1
rm -rf /data/var/dumper/*
echo "=== MATRIX REPORT END ==="
