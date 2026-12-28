@echo off
rem ---------------------------------------------------------------------------
rem  m12.bat -- milestone M12 (Unreal.md U31): a full vehicle, through ombdc, the
rem  Chrono back end and a run.
rem
rem      m12.bat        (after ombdc\build.bat)
rem
rem  Three models:
rem    backends\chrono\m12_corner.ombd  the front and rear suspensions, swung through
rem                                     their travel and steered, against the linkages
rem                                     solved from their points
rem    Examples\wheeled\hmmwv.ombd with backends\chrono\m12_sim.ombd
rem                                     the vehicle on four drives: standing on its
rem                                     brakes, a full-throttle launch through a shift,
rem                                     a stop, and a steady turn. Each layer of it is
rem                                     checked against its own calculation
rem    Examples\wheeled\hmmwv.ombd with its own experiment, hmmwv_sim.ombd
rem                                     only its joints and its steps are checked
rem
rem  The drives run at 2 ms, and the launch's first two seconds at 1 ms as well, which
rem  must agree. All share the machine. `more` ends when all of them have, but tells
rem  nothing of how. So their CSVs are deleted first, and m12_check rejects one that's
rem  missing or short. What they say on stderr, such as steps that didn't converge, goes
rem  to a file each, and any of it is a failure.
rem
rem  ASCII + CRLF only: cmd mis-splits an LF-only batch file.
rem ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0..\.."

set "WHEELED=..\..\OMBD_Specification\Examples\wheeled"
set "OUT=build\chrono"
set "GO=--input brake=1 --input brake=0@0.3"

if not exist build\ombdc.exe (
    echo m12: build\ombdc.exe not found - run ombdc\build.bat first
    exit /b 1
)
if not exist "%OUT%\m12" mkdir "%OUT%\m12"
call backends\chrono\find_cl.bat
if errorlevel 1 exit /b 1

echo === ombdc --backend chrono --adapter ===
build\ombdc.exe --backend chrono --adapter -o "%OUT%" backends\chrono\m12_corner.ombd
if errorlevel 1 exit /b 1
build\ombdc.exe --backend chrono --adapter -o "%OUT%" "%WHEELED%\hmmwv.ombd" "%WHEELED%\hmmwv_sim.ombd"
if errorlevel 1 exit /b 1
build\ombdc.exe --backend chrono --adapter -o "%OUT%\m12" "%WHEELED%\hmmwv.ombd" backends\chrono\m12_sim.ombd
if errorlevel 1 exit /b 1

for %%M in (m12_corner hmmwv m12\hmmwv) do (
    call backends\chrono\build_model.bat "%OUT%\%%M"
    if errorlevel 1 exit /b 1
)
call drivers\batch\build_driver.bat
if errorlevel 1 exit /b 1

echo === m12_check ===
cl /nologo /std:c++17 /O2 /W4 /WX /EHsc /D_CRT_SECURE_NO_WARNINGS /Fo"%OUT%\m12_check.obj" /Fe"%OUT%\m12_check.exe" backends\chrono\m12_check.cpp
if errorlevel 1 (
    echo m12: m12_check FAILED to build
    exit /b 1
)

echo === run ===
del /q "%OUT%\m12_*.csv" "%OUT%\m12_*.err" 2>nul
(
    start "" /b cmd /c "build\ombd_run.exe %OUT%\m12_corner.dll --drift --out %OUT%\m12_corner.csv 2>%OUT%\m12_corner.err || echo it failed>>%OUT%\m12_corner.err"
    start "" /b cmd /c "build\ombd_run.exe %OUT%\hmmwv.dll --drift --step 2e-3 --horizon 6 --out %OUT%\m12_drive.csv 2>%OUT%\m12_drive.err || echo it failed>>%OUT%\m12_drive.err"
    start "" /b cmd /c "build\ombd_run.exe %OUT%\m12\hmmwv.dll --drift --step 2e-3 --horizon 4 --input brake=1 --out %OUT%\m12_rest.csv 2>%OUT%\m12_rest.err || echo it failed>>%OUT%\m12_rest.err"
    start "" /b cmd /c "build\ombd_run.exe %OUT%\m12\hmmwv.dll --drift --step 2e-3 --horizon 4.2 %GO% --input pedal=1@0.3 --out %OUT%\m12_launch.csv 2>%OUT%\m12_launch.err || echo it failed>>%OUT%\m12_launch.err"
    start "" /b cmd /c "build\ombd_run.exe %OUT%\m12\hmmwv.dll --drift --step 1e-3 --horizon 2 %GO% --input pedal=1@0.3 --out %OUT%\m12_fine.csv 2>%OUT%\m12_fine.err || echo it failed>>%OUT%\m12_fine.err"
    start "" /b cmd /c "build\ombd_run.exe %OUT%\m12\hmmwv.dll --drift --step 2e-3 --horizon 7 %GO% --input pedal=1@0.3 --input pedal=0@2.5 --input brake=1@2.5 --out %OUT%\m12_brake.csv 2>%OUT%\m12_brake.err || echo it failed>>%OUT%\m12_brake.err"
    start "" /b cmd /c "build\ombd_run.exe %OUT%\m12\hmmwv.dll --drift --step 2e-3 --horizon 7 %GO% --input cruise_on=1 --input steer_to=0.4 --out %OUT%\m12_turn.csv 2>%OUT%\m12_turn.err || echo it failed>>%OUT%\m12_turn.err"
) 2>&1 | more

echo === check ===
set "FAILED="
for %%R in (corner drive rest launch fine brake turn) do (
    if not exist "%OUT%\m12_%%R.err" (
        echo m12: %%R did not run
        set "FAILED=1"
    )
    for %%F in ("%OUT%\m12_%%R.err") do if not "%%~zF"=="0" (
        echo m12: %%R complained:
        type "%OUT%\m12_%%R.err"
        set "FAILED=1"
    )
)
for %%R in (corner drive rest launch brake turn) do (
    echo --- %%R
    "%OUT%\m12_check.exe" --%%R "%OUT%\m12_%%R.csv"
    if errorlevel 1 set "FAILED=1"
)
echo --- launch, at 1 ms and at 2 ms
"%OUT%\m12_check.exe" --same "%OUT%\m12_fine.csv" "%OUT%\m12_launch.csv" 4e-3
if errorlevel 1 set "FAILED=1"
if defined FAILED (
    echo m12: FAIL
    exit /b 1
)
echo m12: PASS
exit /b 0
