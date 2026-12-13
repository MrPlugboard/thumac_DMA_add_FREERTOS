@echo off
setlocal
python "%~dp0..\build_firmware_release.py" --ota-only %*
exit /b %errorlevel%
