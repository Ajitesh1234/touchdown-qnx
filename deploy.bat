@echo off
rem Copies build\<name> into the running VM at /tmp/<name>.
rem Usage: deploy.bat jitter
rem The VM must already be running (vm.bat). The password is: root
rem The cipher options work around an SSH "Corrupted MAC" error seen in QEMU.
if "%1"=="" (
  echo usage: deploy.bat name
  exit /b 1
)
scp -P 2222 -o Ciphers=aes128-ctr -o MACs=hmac-sha2-256 build\%1 root@localhost:/tmp/%1
if errorlevel 1 (
  echo COPY FAILED - is the VM running and is vtnet0 at 10.0.2.15?
  exit /b 1
)
echo Copied. In the VM run: chmod +x /tmp/%1 ^&^& /tmp/%1
