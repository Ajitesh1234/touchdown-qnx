@echo off
rem Converts trace\td.kev to text with traceprinter and shows a sample so the format can be checked.
cd /d "%~dp0"
where traceprinter >nul 2>nul
if not errorlevel 1 goto have
call "D:\QNX\QNX\qnxsdp-env.bat" >nul
:have
echo --- traceprinter usage (no arguments) ---
traceprinter
echo.
echo --- converting ---
traceprinter -f trace\td.kev > trace\td.txt 2> trace\td_err.txt
echo exit code %errorlevel%
dir trace
echo.
echo --- errors, if any ---
powershell -NoProfile -Command "Get-Content trace\td_err.txt -TotalCount 10"
echo.
echo --- first 30 lines of the text trace ---
powershell -NoProfile -Command "Get-Content trace\td.txt -TotalCount 30"
echo.
echo --- first 15 lines that mention touchdown ---
powershell -NoProfile -Command "Select-String -Path trace\td.txt -Pattern 'touchdown' | Select-Object -First 15 | ForEach-Object { $_.Line }"
echo.
echo Paste everything above into the chat.
pause
