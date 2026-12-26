@echo off
rem ---------------------------------------------------------------------------
rem  m10.bat -- milestone M10 (Unreal.md U29): the pid, sampled and continuous,
rem  and Examples\wheeled\rear_driveline.ombd whole, through ombdc, the Chrono
rem  back end and a run.
rem
rem      m10.bat        (after ombdc\build.bat)
rem
rem  Five models:
rem    Examples\SpeedHold.ombd           an engine that a continuous pid holds at a
rem                                      speed, from its limit, against a closed form
rem    backends\chrono\m10_sampled.ombd  sampled pids: a cascade, the whole law, and the
rem                                      slope that kd works on, all worked out exactly
rem    backends\chrono\m10_limits.ombd   a cascade of continuous pids that meet every
rem                                      limit, against a separate integration
rem    backends\chrono\m10_light.ombd    a converter and a gearbox that slips, with
rem                                      nothing but fluid to hold the gearbox's input
rem    Examples\wheeled\rear_driveline.ombd, twice:
rem      with rear_driveline_sim.ombd    its experiment holds the driveshaft at 2500 rpm
rem      with m10_idle_sim.ombd          left alone, its own pid must idle the engine
rem
rem  m10_sampled also runs at a 0.7 ms step, which never fits its samples. SpeedHold
rem  also runs at 0.1 ms, against limits ten times as tight. rear_driveline's first
rem  3 s, all its shifts and its lock-up closing, also run at 0.2 ms, and the two runs must agree.
rem
rem  m10_limits and m10_light run at 0.2 ms: a pid that leaves its limit, or a gear
rem  that takes hold, does it up to a step late. The throttle's changes are
rem  m10_check.cpp's `changes`: keep the two in step.
rem
rem  The runs share the machine, four or five at a time: one whole rear_driveline takes
rem  over a minute. `more` ends when all of them have, but tells nothing of how. So
rem  their CSVs are deleted first, and m10_check rejects one that's missing or short.
rem
rem  ASCII + CRLF only: cmd mis-splits an LF-only batch file.
rem ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0..\.."

set "EXAMPLES=..\..\OMBD_Specification\Examples"
set "OUT=build\chrono"
set "RUN=start "" /b build\ombd_run.exe"
set "FINE=--step 2e-4"
set "LIGHT=--input throttle=1 --input throttle=0@0.5 --input throttle=0.6@3 --input throttle=0.2@3.5"

if not exist build\ombdc.exe (
    echo m10: build\ombdc.exe not found - run ombdc\build.bat first
    exit /b 1
)
if not exist "%OUT%\m10_idle" mkdir "%OUT%\m10_idle"
call backends\chrono\find_cl.bat
if errorlevel 1 exit /b 1

echo === ombdc --backend chrono --adapter ===
build\ombdc.exe --backend chrono --adapter -o "%OUT%" "%EXAMPLES%\SpeedHold.ombd"
if errorlevel 1 exit /b 1
build\ombdc.exe --backend chrono --adapter -o "%OUT%" "%EXAMPLES%\wheeled\rear_driveline.ombd" "%EXAMPLES%\wheeled\rear_driveline_sim.ombd"
if errorlevel 1 exit /b 1
build\ombdc.exe --backend chrono --adapter -o "%OUT%\m10_idle" "%EXAMPLES%\wheeled\rear_driveline.ombd" backends\chrono\m10_idle_sim.ombd
if errorlevel 1 exit /b 1
for %%M in (m10_sampled m10_limits m10_light) do (
    build\ombdc.exe --backend chrono --adapter -o "%OUT%" backends\chrono\%%M.ombd
    if errorlevel 1 exit /b 1
)

for %%M in (speedHold rearDriveline m10_idle\rearDriveline m10_sampled m10_limits m10_light) do (
    call backends\chrono\build_model.bat "%OUT%\%%M"
    if errorlevel 1 exit /b 1
)
call drivers\batch\build_driver.bat
if errorlevel 1 exit /b 1

echo === m10_check ===
cl /nologo /std:c++17 /O2 /W4 /WX /D_CRT_SECURE_NO_WARNINGS /Fo"%OUT%\m10_check.obj" /Fe"%OUT%\m10_check.exe" backends\chrono\m10_check.cpp
if errorlevel 1 (
    echo m10: m10_check FAILED to build
    exit /b 1
)

echo === run ===
del /q "%OUT%\speedhold*.csv" "%OUT%\m10_*.csv" "%OUT%\rear*.csv" 2>nul
(
    %RUN% "%OUT%\rearDriveline.dll" --out "%OUT%\rear.csv"
    %RUN% "%OUT%\rearDriveline.dll" %FINE% --horizon 3 --out "%OUT%\rear_fine.csv"
    %RUN% "%OUT%\m10_idle\rearDriveline.dll" --out "%OUT%\m10_idle.csv"
    %RUN% "%OUT%\m10_light.dll" %LIGHT% %FINE% --out "%OUT%\m10_light.csv"
    build\ombd_run.exe "%OUT%\m10_sampled.dll" --out "%OUT%\m10_sampled.csv"
    build\ombd_run.exe "%OUT%\m10_sampled.dll" --step 7e-4 --out "%OUT%\m10_sampled_odd.csv"
    build\ombd_run.exe "%OUT%\m10_limits.dll" %FINE% --out "%OUT%\m10_limits.csv"
    build\ombd_run.exe "%OUT%\speedHold.dll" --out "%OUT%\speedhold.csv"
    build\ombd_run.exe "%OUT%\speedHold.dll" --step 1e-4 --out "%OUT%\speedhold_fine.csv"
) | more

echo === check ===
set "FAILED="
"%OUT%\m10_check.exe" "%OUT%\speedhold.csv"
if errorlevel 1 set "FAILED=1"
"%OUT%\m10_check.exe" --fine "%OUT%\speedhold_fine.csv"
if errorlevel 1 set "FAILED=1"
"%OUT%\m10_check.exe" --sampled "%OUT%\m10_sampled.csv"
if errorlevel 1 set "FAILED=1"
"%OUT%\m10_check.exe" --sampled "%OUT%\m10_sampled_odd.csv"
if errorlevel 1 set "FAILED=1"
"%OUT%\m10_check.exe" --limits "%OUT%\m10_limits.csv"
if errorlevel 1 set "FAILED=1"
"%OUT%\m10_check.exe" --light "%OUT%\m10_light.csv"
if errorlevel 1 set "FAILED=1"
"%OUT%\m10_check.exe" --rear "%OUT%\rear.csv"
if errorlevel 1 set "FAILED=1"
"%OUT%\m10_check.exe" --idle "%OUT%\m10_idle.csv"
if errorlevel 1 set "FAILED=1"
"%OUT%\m10_check.exe" --same "%OUT%\rear.csv" "%OUT%\rear_fine.csv" 1e-3
if errorlevel 1 set "FAILED=1"
if defined FAILED (
    echo m10: FAIL
    exit /b 1
)
echo m10: PASS
exit /b 0
