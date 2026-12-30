@echo off
setlocal
if not defined QT_DIR set "QT_DIR=D:\Qt\6.8.3\msvc2022_64"
if not defined OCCT_DIR set "OCCT_DIR=D:\OCCT\OCCT-install-release"
set "PATH=%QT_DIR%\bin;%OCCT_DIR%\win64\vc14\bin;%PATH%"
set "QT_PLUGIN_PATH=%QT_DIR%\plugins"
set "EXE=%~dp0build\src\Main\Release\CAMX_M18.exe"
if not exist "%EXE%" exit /b 1
start "" "%EXE%" %*
