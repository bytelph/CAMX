@echo off
setlocal

rem ---- Toolchain paths (override by setting env vars before running) ----
if not defined QT_DIR   set "QT_DIR=D:\Qt\6.8.3\msvc2022_64"
if not defined OCCT_DIR set "OCCT_DIR=D:\OCCT\OCCT-install-release"

set "CONFIG=Release"
set "EXE=%~dp0build\src\Main\%CONFIG%\CAMX_Twin.exe"

if not exist "%EXE%" (
    echo [ERROR] %EXE% not found. Expected the Release build with TargetName=CAMX_Twin.
    exit /b 1
)

set "PATH=%QT_DIR%\bin;%OCCT_DIR%\win64\vc14\bin;%PATH%"
set "QT_PLUGIN_PATH=%QT_DIR%\plugins"
set "QT_FORCE_STDERR_LOGGING=1"

echo [CAMX] Launching %CONFIG%: %EXE%
start "" "%EXE%" %*
endlocal
