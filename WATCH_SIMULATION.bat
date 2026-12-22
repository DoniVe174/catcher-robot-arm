@echo off
rem Double-click to watch the arm catch a ball and throw it back. The first run installs the simulator into .venv.
setlocal
cd /d "%~dp0"
if not exist "sim\live\play.py" (
  echo Please extract the whole ZIP first: right-click it and choose Extract All.
  goto fail
)
set "PY=.venv\Scripts\python.exe"
if not exist "%PY%" (
  echo First run: setting up...
  py -3 -m venv .venv 2>nul || python -m venv .venv
)
if not exist "%PY%" (
  echo Python was not found. Install it from https://www.python.org/downloads/ and try again.
  goto fail
)
"%PY%" -c "import mujoco, numpy" 2>nul || (
  echo Downloading the simulator. This takes a minute or so...
  "%PY%" -m pip install --disable-pip-version-check -q -r sim\requirements.txt || goto fail
)
"%PY%" sim\live\play.py %* || goto fail
exit /b 0
:fail
echo.
echo The simulation could not start. The message above says why.
pause
exit /b 1
