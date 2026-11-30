#!/bin/sh
# Resource-manager demo, run inside the QNX VM (boot with: vm.bat icount):   sh /tmp/rm_demo.sh
chmod +x /tmp/rocket_rm /tmp/rocket_ctl
echo "=== RESOURCE MANAGER DEMO BEGIN ==="
uname -a
slay rocket_rm >/dev/null 2>&1
/tmp/rocket_rm > /tmp/rm.log 2>&1 &
sleep 2
cat /tmp/rm.log
echo "--- device nodes"
ls -l /dev/rocket
echo "--- process"
pidin -p rocket_rm 2>/dev/null | head -3
echo "--- self test (read, good write, corrupt write, stale write, text write, devctl)"
/tmp/rocket_ctl selftest
echo "--- shell access: write a text command, then try to read the write-only node"
echo "0.6 0.01" > /dev/rocket/gimbal && echo "echo > /dev/rocket/gimbal: ok"
cat /dev/rocket/gimbal 2>&1 | head -c 20; echo "(reading the write-only node is refused, as expected)"
echo "--- full landing flown through the device files"
/tmp/rocket_ctl fly
slay rocket_rm >/dev/null 2>&1
echo "=== RESOURCE MANAGER DEMO END ==="
