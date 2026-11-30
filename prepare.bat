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
echo [2/3] Starting the VM in a new window. Waiting 100 s for it to come up...
start "QNX VM" cmd /c vm.bat
timeout /t 100 /nobreak >nul
echo [3/3] Copying files in. Type the password  root  when asked.
scp -P 2222 -o Ciphers=aes128-ctr -o MACs=hmac-sha2-256 -o StrictHostKeyChecking=no -o UserKnownHostsFile=NUL build\touchdown web\index.html scripts\matrix.sh scripts\trials.sh scripts\experiment.sh scripts\trace.sh root@localhost:/tmp/
if errorlevel 1 goto copyfail
echo.
echo DONE. Now:
echo   1. Click the VM window, press Ctrl+A then X to quit it.
echo   2. In a window opened by qnxshell.bat run:  vm.bat icount
echo   3. At the # prompt run ONE of:
echo        /tmp/touchdown serve 8080 /tmp/index.html     (then open http://localhost:8080)
echo        sh /tmp/matrix.sh                             (11 fault cases)
echo        sh /tmp/trials.sh                             (repeat trials with recovery latency)
echo        sh /tmp/experiment.sh 10                      (ablation study, writes /tmp/results.csv)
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
