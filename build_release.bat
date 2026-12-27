@echo off
setlocal

rem ---- Toolchain paths (override by setting env vars before running) ----
if not defined QT_DIR     set "QT_DIR=D:\Qt\6.8.2\msvc2022_64"
if not defined OCCT_DIR   set "OCCT_DIR=D:\OCCT\OCCT-install-release"
if not defined VS_VCVARS  set "VS_VCVARS=D:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvars64.bat"
if not defined NINJA_EXE  set "NINJA_EXE=D:\Qt\Tools\Ninja\ninja.exe"

set "ROOT=%~dp0"
set "BUILD_DIR=%ROOT%build\Release"
set "CONFIG=Release"

set "CMAKE=cmake"
where cmake >nul 2>nul
if errorlevel 1 (
    if exist "D:\Qt\Tools\CMake_64\bin\cmake.exe" (
        set "CMAKE=D:\Qt\Tools\CMake_64\bin\cmake.exe"
    ) else (
        echo [ERROR] cmake not found in PATH.
        exit /b 1
    )
)

rem Ninja requires the MSVC developer environment on PATH
if exist "%VS_VCVARS%" call "%VS_VCVARS%" >nul 2>nul

if not exist "%BUILD_DIR%\CMakeCache.txt" (
    if not exist "%NINJA_EXE%" (
        echo [ERROR] Ninja not found: %NINJA_EXE%
        exit /b 1
    )
    echo [CAMX] Configuring %CONFIG% ...
    "%CMAKE%" -S "%ROOT%." -B "%BUILD_DIR%" -G Ninja ^
        -DCMAKE_BUILD_TYPE=%CONFIG% ^
        -DCMAKE_MAKE_PROGRAM="%NINJA_EXE%" ^
        -DCMAKE_PREFIX_PATH="%QT_DIR%" ^
        -DCAMX_WITH_OCCT=ON ^
        -DCAMX_BUILD_TESTS=ON
    if errorlevel 1 (
        echo [ERROR] CMake configure failed.
        exit /b 1
    )
)

echo [CAMX] Building %CONFIG% ...
"%CMAKE%" --build "%BUILD_DIR%"
if errorlevel 1 (
    echo [ERROR] Build failed.
    exit /b 1
)

echo [CAMX] %CONFIG% build succeeded: %BUILD_DIR%\src\Main\CAMX.exe
endlocal
