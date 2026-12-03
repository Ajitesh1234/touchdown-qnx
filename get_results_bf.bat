@echo off
rem Copies the compound-fault results and the regression re-runs out of the VM into results\qnx-backup-faults\ . Run while the VM is booted NORMALLY (vm.bat, not icount).
cd /d "%~dp0"
where scp >nul 2>nul
if not errorlevel 1 goto have
call "D:\QNX\QNX\qnxsdp-env.bat" >nul
:have
if not exist results mkdir results
if not exist results\qnx-backup-faults mkdir results\qnx-backup-faults
set "SCPO=-P 2222 -o Ciphers=aes128-ctr -o MACs=hmac-sha2-256 -o StrictHostKeyChecking=no -o UserKnownHostsFile=NUL"
echo Type the password  root  when asked (once per file).
scp %SCPO% root@localhost:/tmp/bf_booster.csv results\qnx-backup-faults\booster.csv
scp %SCPO% root@localhost:/tmp/bf_instrument.csv results\qnx-backup-faults\instrument.csv
scp %SCPO% root@localhost:/tmp/reg_booster.csv results\qnx-backup-faults\regression-booster.csv
scp %SCPO% root@localhost:/tmp/reg_instrument.csv results\qnx-backup-faults\regression-instrument.csv
echo.
dir /b results\qnx-backup-faults
echo Now run the commands in the chat (analyze.py and compare_runs.py).
pause
