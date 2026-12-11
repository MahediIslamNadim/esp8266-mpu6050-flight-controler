@echo off
setlocal
title Build MPFC Studio.exe
cd /d "%~dp0"

set "PY=py -3"
%PY% -V >nul 2>nul
if errorlevel 1 set "PY=python"
%PY% -V >nul 2>nul
if errorlevel 1 goto nopython

%PY% -m PyInstaller --version >nul 2>nul
if errorlevel 1 (
  echo Installing PyInstaller ...
  %PY% -m pip install --upgrade pyinstaller || goto fail
)

echo Building single-file windowed executable ...
%PY% -m PyInstaller --noconfirm --clean mpfc_studio.spec || goto fail
echo.
echo Done: "%~dp0dist\MPFCStudio.exe"
echo Keep the .exe inside this repository checkout so "Build with PlatformIO"
echo can find firmware\platformio.ini, or simply use Browse to pick a .bin.
pause
exit /b 0

:nopython
echo [ERROR] Python 3.10+ not found in PATH.
pause
exit /b 1

:fail
echo [ERROR] Build failed, see the PyInstaller output above.
pause
exit /b 1
