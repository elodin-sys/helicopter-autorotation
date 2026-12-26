@echo off
setlocal
pushd "%~dp0"
set "EDITOR_EXE=elodin.exe"
if exist "elodin.exe" set "EDITOR_EXE=.\elodin.exe"
if defined ELODIN_EXE set "EDITOR_EXE=%ELODIN_EXE%"
set "CASE=comparison"
set "LAYOUT=compare.kdl"
if /I "%~1"=="nominal" set "CASE=nominal"
if /I "%~1"=="height_delay" set "CASE=height_delay"
if /I "%~1"=="height_predicted" set "CASE=height_predicted"
if /I "%~1"=="missed_guard" set "CASE=missed_guard"
if /I "%~1"=="missed_raw" set "CASE=missed_raw"
if /I not "%CASE%"=="comparison" set "LAYOUT=landing.kdl"
set "RUN=build\run"
if not exist "%RUN%\%CASE%\db\db_state" set "RUN=recordings"
if not exist "%RUN%\%CASE%\db\db_state" (
    echo Generate the recordings first with python experiment.py --offline
    pause
    popd
    exit /b 1
)
"%EDITOR_EXE%" editor "%RUN%\%CASE%\db" --addr 127.0.0.1:32642 --read-only --schematic "%LAYOUT%" --offline --replay
if errorlevel 1 (
    echo The replay could not open. Check that Elodin 0.23 is installed and its window settings are writable.
    echo The official portable elodin.exe can also sit beside this launcher.
    pause
)
popd
endlocal
