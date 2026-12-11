@echo off
setlocal
title MPFC Studio - ESP8266 Flight Controller
cd /d "%~dp0"

rem --- Find Python 3.10+ (Windows launcher "py" preferred) ------------------
set "PY=py -3"
%PY% -V >nul 2>nul
if errorlevel 1 set "PY=python"
%PY% -V >nul 2>nul
if errorlevel 1 goto nopython

%PY% -c "import tkinter" >nul 2>nul
if errorlevel 1 goto notk

rem --- Optional helpers (esptool / pyserial) are checked at runtime ---------
%PY% "%~dp0mpfc_studio.py" %*
if errorlevel 1 (
  echo.
  echo MPFC Studio exited with an error. See the message above.
  pause
)
exit /b 0

:nopython
echo [ERROR] Python 3.10 or newer was not found in PATH.
echo Install from https://www.python.org/downloads/windows/ and tick "Add python.exe to PATH".
pause
exit /b 1

:notk
echo [ERROR] tkinter is missing. Re-run the Python installer, choose "Modify",
echo and enable "tcl/tk and IDLE".
pause
exit /b 1
