@echo off
setlocal
python "%~dp0supports\build_firmware_release.py" %*
exit /b %errorlevel%
