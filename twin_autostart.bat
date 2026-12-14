@echo off
REM twin_autostart.bat - Windows version of twin_autostart.sh: makes sure a Go2 digital twin is running.
REM Reuses a twin that listens on the twin port, otherwise starts "python go2_twin.py" in its own
REM minimised window (Windows needs no mjpython) and waits until it is up. The twin keeps running
REM after your script ends; stop it by closing its viewer or its "Go2 twin" window.
REM Called by run_with_twin.bat here and by the control repos' run_with_twin.bat; exit code 0 = twin ready.
REM
REM Master values (environment): TWIN_AUTOSTART 1 (0 = only check, never start), GO2_TWIN_PORT 8765,
REM   TWIN_WAIT_S 60, PYTHON (default: the shared venv ..\.venv made by setup.bat, else python on PATH).
REM
REM Author: Emma L. D. Lieker, 2026-12-11, Version 1.0.0
setlocal

REM ---- MASTER VALUES -----------------------------------------------------------
set "HERE=%~dp0"
if not defined GO2_TWIN_PORT set "GO2_TWIN_PORT=8765"
if not defined TWIN_AUTOSTART set "TWIN_AUTOSTART=1"
if not defined TWIN_WAIT_S set "TWIN_WAIT_S=60"
if not defined PYTHON if exist "%HERE%..\.venv\Scripts\python.exe" set "PYTHON=%HERE%..\.venv\Scripts\python.exe"
if not defined PYTHON set "PYTHON=python"
REM -------------------------------------------------------------------------------

call :listening
if not errorlevel 1 goto reuse
if not "%TWIN_AUTOSTART%"=="1" goto notwin

echo [twin] no twin on port %GO2_TWIN_PORT%, starting one in its own window: "%PYTHON%" go2_twin.py
REM Own window = own console, so Ctrl+C in your script's window does not stop the shared twin.
powershell -NoProfile -Command "Start-Process -FilePath $env:PYTHON -ArgumentList 'go2_twin.py','--port',$env:GO2_TWIN_PORT -WorkingDirectory $env:HERE -WindowStyle Minimized"
if errorlevel 1 goto failed

for /l %%i in (1,1,%TWIN_WAIT_S%) do (
  call :listening
  if not errorlevel 1 goto ready
  ping -n 2 127.0.0.1 >nul
)
goto failed

:reuse
echo [twin] using the twin already running on port %GO2_TWIN_PORT%
exit /b 0

:ready
echo [twin] twin ready; it stays open when your script ends
exit /b 0

:notwin
echo [twin] no twin on port %GO2_TWIN_PORT%. Start it first: "%PYTHON%" go2_twin.py
exit /b 1

:failed
echo [twin] no twin on port %GO2_TWIN_PORT% after %TWIN_WAIT_S% s.
echo [twin] Run it by hand to see the error:  cd /d "%HERE%" ^&^& "%PYTHON%" go2_twin.py
exit /b 1

:listening
REM netstat only lists the port; a test connection would show up in the twin's log
netstat -ano -p TCP | findstr /r /c:":%GO2_TWIN_PORT% .*LISTENING" >nul
exit /b %errorlevel%
