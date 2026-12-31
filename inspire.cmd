@echo off
setlocal
python.exe -B "%~dp0inspire.py" %*
exit /b %errorlevel%
