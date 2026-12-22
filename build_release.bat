@echo off
setlocal

rem ---- Toolchain paths (override by setting env vars before running) ----
if not defined QT_DIR   set "QT_DIR=D:\Qt\6.8.3\msvc2022_64"
if not defined OCCT_DIR set "OCCT_DIR=D:\OCCT\OCCT-install-release"

set "ROOT=%~dp0"
set "BUILD_DIR=%ROOT%build"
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

if not exist "%BUILD_DIR%\CMakeCache.txt" (
    echo [CAMX] Configuring %CONFIG% ...
    "%CMAKE%" -S "%ROOT%." -B "%BUILD_DIR%" -G "Visual Studio 17 2022" -A x64 ^
        -DCMAKE_PREFIX_PATH="%QT_DIR%" ^
        -DCAMX_WITH_OCCT=ON ^
        -DCAMX_BUILD_TESTS=ON
    if errorlevel 1 (
        echo [ERROR] CMake configure failed.
        exit /b 1
    )
)

echo [CAMX] Building %CONFIG% ...
"%CMAKE%" --build "%BUILD_DIR%" --config %CONFIG% --parallel
if errorlevel 1 (
    echo [ERROR] Build failed.
    exit /b 1
)

echo [CAMX] %CONFIG% build succeeded: %BUILD_DIR%\src\Main\%CONFIG%\CAMX.exe
endlocal
