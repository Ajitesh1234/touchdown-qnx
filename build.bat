@echo off
rem Compiles src\<name>.c for QNX 8.0 x86_64 into build\<name>.
rem Usage: build.bat jitter
rem Run it from a window opened by qnxshell.bat (needs qcc on the PATH).
if "%1"=="" (
  echo usage: build.bat name
  exit /b 1
)
if not exist build mkdir build
qcc -Vgcc_ntox86_64 -o build\%1 src\%1.c
if errorlevel 1 (
  echo BUILD FAILED
  exit /b 1
)
echo Built build\%1
