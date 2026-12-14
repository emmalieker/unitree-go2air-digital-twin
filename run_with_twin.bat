@echo off
REM run_with_twin.bat - Windows version of run_with_twin.sh: run one of your Go2 scripts against the
REM digital twin instead of the dog.
REM
REM Usage:  run_with_twin.bat path\to\go2_keyboard.py [script args]
REM         set PYTHON=C:\path\to\python.exe   (optional; default: the shared venv ..\.venv)
REM
REM How: twin_autostart.bat reuses the running twin or starts "python go2_twin.py" (left running
REM afterwards; set TWIN_AUTOSTART=0 to turn that off). Then twin_shim\ goes first on PYTHONPATH, so
REM the script's "import unitree_webrtc_connect" loads the twin stand-in. The script itself is unchanged.
REM PYTHONUTF8=1 keeps names and log text in UTF-8 (Windows would otherwise use its old code page).
REM
REM Author: Emma L. D. Lieker, 2026-12-11, Version 1.0.0
setlocal

REM ---- MASTER VALUES -----------------------------------------------------------
set "HERE=%~dp0"
if not defined PYTHON if exist "%HERE%..\.venv\Scripts\python.exe" set "PYTHON=%HERE%..\.venv\Scripts\python.exe"
if not defined PYTHON set "PYTHON=python"
REM -------------------------------------------------------------------------------

if "%~1"=="" goto usage
if not exist "%~1" goto noscript
set "SCRIPT_DIR=%~dp1"
set "SCRIPT_NAME=%~nx1"

call "%HERE%twin_autostart.bat"
if errorlevel 1 exit /b 1

set "ARGS="
:collect
shift
if "%~1"=="" goto run
set ARGS=%ARGS% %1
goto collect

:run
set "SHIM=%HERE%twin_shim"
if defined PYTHONPATH set "SHIM=%SHIM%;%PYTHONPATH%"
set "PYTHONPATH=%SHIM%"
set "PYTHONUTF8=1"
cd /d "%SCRIPT_DIR%"
"%PYTHON%" "%SCRIPT_NAME%"%ARGS%
exit /b %errorlevel%

:usage
echo Usage: %~nx0 script.py [args]
exit /b 1

:noscript
echo Script not found: %~1
exit /b 1
