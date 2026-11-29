#!/bin/sh
# Records a QNX kernel trace (tracelogger) while Touchdown kills its flight controller and recovers.
# Boot with:  vm.bat icount   log in, then:  sh /tmp/trace.sh
rm -f /tmp/td.kev /tmp/td.out
echo "=== TRACE RUN BEGIN ==="
tracelogger -w -F 1 -k 64 -b 256 -s 12 -f /tmp/td.kev &
sleep 1
/tmp/touchdown qnx kill 4 > /tmp/td.out 2>&1
wait
ls -l /tmp/td.kev
grep -E "RESULT|event" /tmp/td.out
echo "=== TRACE RUN END ==="
