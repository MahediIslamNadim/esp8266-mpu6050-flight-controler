@echo off
rem ===========================================================================
rem  Build MPFCStudio.exe  -  single-file, windowed (no console) app
rem
rem  Double-click this file on Windows 10/11 (Python 3.10+ from python.org).
rem  Result:  dist\MPFCStudio.exe  (copy anywhere; no Python needed to run it)
rem ===========================================================================
setlocal
title Build MPFC Studio.exe
cd /d "%~dp0"

rem --- Locate Python 3.10+ (Windows "py" launcher preferred) -----------------
set "PY=py -3"
%PY% -V >nul 2>nul
if errorlevel 1 set "PY=python"
%PY% -V >nul 2>nul
if errorlevel 1 goto nopython
%PY% -c "import sys;raise SystemExit(0 if sys.version_info>=(3,10) else 1)" >nul 2>nul
if errorlevel 1 goto oldpython

rem --- PyInstaller (build-time tool only; not required to RUN the exe) -------
%PY% -m PyInstaller --version >nul 2>nul
if errorlevel 1 (
  echo Installing PyInstaller ...
  %PY% -m pip install --upgrade pyinstaller || goto fail
)

rem --- Regenerate the Windows version resource from mpfc_core.VERSION --------
%PY% gen_version_info.py || goto fail

echo.
echo Building single-file windowed executable ...
%PY% -m PyInstaller --noconfirm --clean mpfc_studio.spec || goto fail
if not exist "dist\MPFCStudio.exe" goto fail

echo.
echo Verifying the packaged exe (headless self-test) ...
rem The exe is windowed; its --self-test still returns a proper exit code.
dist\MPFCStudio.exe --self-test >nul 2>&1
if errorlevel 1 (
  echo [WARN] The exe was produced but its self-test did not pass.
  echo        Try:  dist\MPFCStudio.exe --self-test
) else (
  echo Self-test passed.
)

echo.
echo ============================================================
echo  DONE:  %~dp0dist\MPFCStudio.exe
echo ------------------------------------------------------------
echo  Double-click MPFCStudio.exe to launch - no Python needed.
echo  To build/flash firmware from source, keep the .exe inside
echo  this repository folder, or use Browse to pick a .bin file.
echo ============================================================
pause
exit /b 0

:nopython
echo [ERROR] Python 3.10+ not found in PATH.
echo Install from https://www.python.org/downloads/windows/ and tick "Add python.exe to PATH".
pause
exit /b 1

:oldpython
echo [ERROR] Python 3.10 or newer is required to build. Found an older version.
pause
exit /b 1

:fail
echo [ERROR] Build failed - see the PyInstaller output above.
pause
exit /b 1
