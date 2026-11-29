#!/bin/sh
# Runs the Touchdown fault matrix inside the QNX VM and prints a compact report.
# Boot with:  vm.bat icount   log in as root, then:  sh /tmp/step2.sh
chmod +x /tmp/touchdown
echo "=== STEP2 REPORT BEGIN ==="
uname -a
for args in "qnx none" "naive none" "qnx kill" "naive kill" "qnx segv" "naive segv" "qnx hang" "qnx leak" "qnx hog" "qnx bug" "naive bug"; do
  echo "--- touchdown $args 8"
  /tmp/touchdown $args 8 > /tmp/out.txt 2>&1
  echo "exit code: $?"
  grep -E "RESULT|event" /tmp/out.txt
  pidin 2>/dev/null | grep -c touchdown | sed 's/^/leftover touchdown processes: /'
done
echo "=== STEP2 REPORT END ==="
