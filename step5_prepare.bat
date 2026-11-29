@echo off
rem Touchdown step 5: build touchdown_mp (QNX message passing), boot the VM, copy files in.
cd /d "%~dp0"
where qcc >nul 2>nul
if not errorlevel 1 goto haveqcc
echo Loading QNX environment...
call "D:\QNX\QNX\qnxsdp-env.bat" >nul
set "PATH=D:\qemu;%PATH%"
set "TMPDIR=D:\tmp"
:haveqcc
echo [1/3] Building touchdown_mp...
call build.bat touchdown_mp -lm -lsocket
if errorlevel 1 goto buildfail
echo [2/3] Starting the VM in a new window. Waiting 100 s for it to come up...
start "QNX VM" cmd /c vm.bat
timeout /t 100 /nobreak >nul
echo [3/3] Copying files in. Type the password  root  when asked.
scp -P 2222 -o Ciphers=aes128-ctr -o MACs=hmac-sha2-256 -o StrictHostKeyChecking=no -o UserKnownHostsFile=NUL build\touchdown_mp web\index.html scripts\step5.sh root@localhost:/tmp/
if errorlevel 1 goto copyfail
echo.
echo DONE. Now:
echo   1. Click the VM window, press Ctrl+A then X to quit it.
echo   2. In a window opened by qnxshell.bat run:  vm.bat icount
echo   3. At the # prompt type:  sh /tmp/step5.sh
echo      Wait for STEP5 REPORT END, then paste everything between BEGIN and END into the chat.
echo   4. Then start the dashboard:  /tmp/touchdown_mp serve 8080 /tmp/index.html
echo      and open http://localhost:8080 , choose fault bug, press Run A/B, and send a screenshot.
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
