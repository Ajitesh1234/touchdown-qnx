@echo off
rem Copies the ablation results out of the VM into results\qnx\ . Run while the VM is booted NORMALLY (vm.bat, not icount).
cd /d "%~dp0"
where scp >nul 2>nul
if not errorlevel 1 goto have
call "D:\QNX\QNX\qnxsdp-env.bat" >nul
:have
if not exist results mkdir results
if not exist results\qnx mkdir results\qnx
scp -P 2222 -o Ciphers=aes128-ctr -o MACs=hmac-sha2-256 -o StrictHostKeyChecking=no -o UserKnownHostsFile=NUL root@localhost:/tmp/results.csv results\qnx\results.csv
if errorlevel 1 goto fail
echo.
for /f %%a in ('find /c /v "" ^< results\qnx\results.csv') do echo results.csv has %%a lines
echo Now run:  python tools\analyze.py results\qnx\results.csv docs\ablation-results.md
goto end
:fail
echo COPY FAILED. Is the VM running with plain vm.bat (not icount)? Is /tmp/results.csv there?
:end
pause
