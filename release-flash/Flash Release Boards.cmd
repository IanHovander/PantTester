@echo off
rem Double-click to flash the release (DEBUG_MODE 0) firmware onto boards one after another.
rem Add -Rebuild after the .ps1 path to rebuild the snapshot from the current sketch first.
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0Flash-Release.ps1" %*
echo.
pause
