#!/bin/sh
# Runs the three flight1 tests inside the QNX VM and prints a compact report.
# Boot the VM with:  vm.bat icount   then log in as root and run:  sh /tmp/step1.sh
chmod +x /tmp/flight1
echo "=== STEP1 REPORT BEGIN ==="
uname -a
for args in "rt 0" "rt 2" "normal 2"; do
  echo "--- flight1 $args"
  /tmp/flight1 $args > /tmp/out.txt 2>&1
  echo "exit code: $?"
  head -3 /tmp/out.txt
  echo "..."
  tail -3 /tmp/out.txt
done
echo "=== STEP1 REPORT END ==="
