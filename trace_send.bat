@echo off
rem Copies scripts\trace.sh into the VM. Run while the VM is booted normally (vm.bat).
cd /d "%~dp0"
scp -P 2222 -o Ciphers=aes128-ctr -o MACs=hmac-sha2-256 -o StrictHostKeyChecking=no -o UserKnownHostsFile=NUL scripts\trace.sh root@localhost:/tmp/
echo.
echo If that asked for a password, type root. Now quit the VM (Ctrl+A then X) and boot with: vm.bat icount
pause
