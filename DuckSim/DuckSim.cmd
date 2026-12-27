@echo off
setlocal
cd /d "%~dp0"
if not exist "build\DuckSim.jar" (
    where pwsh >nul 2>&1
    if errorlevel 1 (
        echo Install PowerShell 7 and JDK 25+ to build from source, or use the Windows app release.
        pause
        exit /b 1
    )
    pwsh -NoProfile -File scripts\build.ps1
    if errorlevel 1 (
        pause
        exit /b 1
    )
)
start "" javaw --enable-native-access=ALL-UNNAMED -jar "build\DuckSim.jar" %*
