@echo off
setlocal

rem Copy the two calibration JSON files from the project root into Release.
rem Existing files are overwritten.

set "ROOT=%~dp0"
set "TARGET=%ROOT%PhoenixHeadTracker\bin\x64\Release"

if not exist "%TARGET%\" (
    echo Target folder not found: %TARGET%
    exit /b 1
)

set "MISSING=0"
for %%F in (rayneo_mag_calibration.json rayneo_constrained_calibration.json) do (
    if not exist "%ROOT%%%F" (
        echo Missing file: %ROOT%%%F%
        set "MISSING=1"
    )
)

if "%MISSING%"=="1" (
    echo Run calibration and fitting in the project root first.
    exit /b 1
)

for %%F in (rayneo_mag_calibration.json rayneo_constrained_calibration.json) do (
    copy /Y "%ROOT%%%F" "%TARGET%\%%F" >nul
    if errorlevel 1 (
        echo Copy failed: %%F
        exit /b 1
    )
    echo Updated %TARGET%\%%F
)

echo Done. You can start PhoenixHeadTracker.exe from the Release folder now.
endlocal
