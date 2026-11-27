@echo off
rem Opens a Command Prompt with the QNX SDP 8.0 toolchain and QEMU ready.
rem Double-click this file, or run it from the project folder.
rem Edit the three paths below if your install locations differ.
set QNX_ENV=D:\QNX\QNX\qnxsdp-env.bat
set QEMU_DIR=D:\qemu
set WORK_TMP=D:\tmp

call "%QNX_ENV%" >nul
set PATH=%QEMU_DIR%;%PATH%
set TMPDIR=%WORK_TMP%
if not exist "%WORK_TMP%" mkdir "%WORK_TMP%"
cd /d "%~dp0"
echo QNX environment loaded. Try: qcc -V
cmd /k
