@echo off
REM Opens the 3D physics viewer + the VIPER web UI. Drive the snake from the browser.
cd /d "%~dp0"
REM This venv has MuJoCo 3.3.7: Smart App Control blocks the 4.0.1 in the main Python.
set "SIM_PY=%USERPROFILE%\venvs\snakesim\Scripts\python.exe"
if not exist "%SIM_PY%" set "SIM_PY=python"
"%SIM_PY%" run_sim.py %*
pause
