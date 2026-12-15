@echo off
title Dashboard DAQ hidroponico
rem Usa el Python de PlatformIO, que ya trae pyserial.
set PY=%USERPROFILE%\.platformio\penv\Scripts\python.exe
if not exist "%PY%" set PY=python
"%PY%" "%~dp0servidor.py" %*
pause
