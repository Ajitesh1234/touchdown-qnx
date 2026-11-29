@echo off
rem Touchdown step 1, part A: build flight1, boot the VM normally, copy files in.
rem Run from a window opened by qnxshell.bat (same folder as build.bat).
echo [1/3] Building flight1...
call build.bat flight1 -lm
if errorlevel 1 (
  echo.
  echo BUILD FAILED - copy everything above into the chat and stop here.
  exit /b 1
)
echo [2/3] Starting the VM in a new window (normal boot). Waiting 100 s for it to come up...
start "QNX VM" cmd /c vm.bat
timeout /t 100 /nobreak >nul
echo [3/3] Copying files in. Type the password  root  when asked.
scp -P 2222 -o Ciphers=aes128-ctr -o MACs=hmac-sha2-256 -o StrictHostKeyChecking=no -o UserKnownHostsFile=NUL build\flight1 scripts\step1.sh root@localhost:/tmp/
if errorlevel 1 (
  echo.
  echo COPY FAILED - VM may need more time. Wait 30 s and run the scp line again, or paste the error in the chat.
  exit /b 1
)
echo.
echo DONE. Now:
echo   1. Click the VM window, press Ctrl+A then X to quit it.
echo   2. In this window run:  vm.bat icount
echo   3. When the login prompt appears, log in (root) and type:  sh /tmp/step1.sh
echo   4. Select the text between STEP1 REPORT BEGIN and END and paste it into the chat.
