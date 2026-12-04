@echo off
rem Builds touchdown for QNX 8.0 (x86_64), boots the VM normally and copies the files in.
rem Works by double-click or from a qnxshell.bat window. Edit the paths below if yours differ.
cd /d "%~dp0"
where qcc >nul 2>nul
if not errorlevel 1 goto haveqcc
echo Loading QNX environment...
call "D:\QNX\QNX\qnxsdp-env.bat" >nul
set "PATH=D:\qemu;%PATH%"
set "TMPDIR=D:\tmp"
:haveqcc
echo [1/3] Building touchdown...
call build.bat touchdown -lm -lsocket
if errorlevel 1 goto buildfail
echo [1a/3] Building the instrument-plant build (second plant, same architecture)...
call build.bat touchdown_inst -lm -lsocket
if errorlevel 1 goto buildfail
echo [1b/3] Building the resource-manager demo (optional; the main program does not depend on it)...
if exist build\rocket_rm del build\rocket_rm
if exist build\rocket_ctl del build\rocket_ctl
call build.bat rocket_rm -lm
if errorlevel 1 echo WARNING: rocket_rm did not build. Paste the lines above into the chat. Continuing without it.
call build.bat rocket_ctl -lm
if errorlevel 1 echo WARNING: rocket_ctl did not build. Paste the lines above into the chat. Continuing without it.
echo [2/3] Starting the VM in a new window. Waiting 100 s for it to come up...
start "QNX VM" cmd /c vm.bat
timeout /t 100 /nobreak >nul
echo [3/3] Copying files in. Type the password  root  when asked.
scp -P 2222 -o Ciphers=aes128-ctr -o MACs=hmac-sha2-256 -o StrictHostKeyChecking=no -o UserKnownHostsFile=NUL build\touchdown build\touchdown_inst web\index.html scripts\matrix.sh scripts\trials.sh scripts\experiment.sh scripts\trace.sh scripts\backup_faults.sh scripts\regression.sh root@localhost:/tmp/
if errorlevel 1 goto copyfail
if not exist build\rocket_rm goto skiprm
if not exist build\rocket_ctl goto skiprm
echo Copying the resource-manager demo. Type the password  root  again.
scp -P 2222 -o Ciphers=aes128-ctr -o MACs=hmac-sha2-256 -o StrictHostKeyChecking=no -o UserKnownHostsFile=NUL build\rocket_rm build\rocket_ctl scripts\rm_demo.sh root@localhost:/tmp/
:skiprm
echo.
echo DONE. Now:
echo   1. In the VM window at the # prompt run:  sync   then press Ctrl+A, release, then X to quit it.
echo   2. In a window opened by qnxshell.bat run:  vm.bat icount
echo   3. At the # prompt first run:  chmod +x /tmp/touchdown /tmp/touchdown_inst /tmp/rocket_rm /tmp/rocket_ctl
echo      then run ONE of:
echo        /tmp/touchdown serve 8080 /tmp/index.html     (then open http://localhost:8080)
echo        sh /tmp/matrix.sh                             (11 fault cases)
echo        sh /tmp/trials.sh                             (repeat trials with recovery latency)
echo        sh /tmp/experiment.sh 10                      (ablation study, writes /tmp/results.csv)
echo        sh /tmp/backup_faults.sh                      (compound faults: the backup in command fails too)
echo        sh /tmp/regression.sh                         (re-run published cells after a monitor change)
echo        /tmp/touchdown_inst qnx hang 5                (second plant: instrument insertion)
echo        sh /tmp/rm_demo.sh                            (resource manager: /dev/rocket/imu and /dev/rocket/gimbal)
echo        sh /tmp/trace.sh                              (kernel trace of a kill and recovery)
goto end
:buildfail
echo.
echo BUILD FAILED - copy everything above into the chat.
goto end
:copyfail
echo.
echo COPY FAILED - VM may need more time. Wait 30 s and run this file again, or paste the error in the chat.
:end
echo.
pause
