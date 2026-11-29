@echo off
rem Copies the trace out of the VM into the trace\ folder. Run while the VM is booted normally (vm.bat).
cd /d "%~dp0"
where qcc >nul 2>nul
if not errorlevel 1 goto have
call "D:\QNX\QNX\qnxsdp-env.bat" >nul
:have
if not exist trace mkdir trace
scp -P 2222 -o Ciphers=aes128-ctr -o MACs=hmac-sha2-256 -o StrictHostKeyChecking=no -o UserKnownHostsFile=NUL root@localhost:/tmp/td.kev root@localhost:/tmp/td.out trace\
echo.
dir trace
echo.
echo --- looking for the trace viewer tool on this PC ---
where traceprinter
traceprinter -h
echo.
echo Paste everything above into the chat.
pause
