@echo off
pushd "%~dp0.." || exit /b 1
python -m supports.thumac_monitor
set "MONITOR_EXIT=%ERRORLEVEL%"
popd
if not "%MONITOR_EXIT%"=="0" pause
exit /b %MONITOR_EXIT%
