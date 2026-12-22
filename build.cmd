@echo off
python -B "%~dp0build.py"
if errorlevel 1 pause
