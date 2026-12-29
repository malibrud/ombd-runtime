@echo off
rem ---------------------------------------------------------------------------
rem  m15.bat -- milestone M15 (Unreal.md U34): uneven ground, and shocks that
rem  follow measured curves, through ombdc, the Chrono back end and a run.
rem
rem      m15.bat        (after ombdc\build.bat)
rem
rem  Five models:
rem    Examples\wheeled\bump_rig.ombd
rem                                    one corner of an HMMWV over a bump, against a
rem                                    separate integration, and itself at half the step
rem    backends\chrono\m15_plane.ombd  one rig on level ground, on the same ground as a
rem                                    map, and turned onto a map that slopes: all alike
rem    backends\chrono\m15_bumps.ombd  two guided wheels over bumps, one of them steered
rem                                    and leaning, against every bristle's tip
rem    backends\chrono\m15_shock.ombd  three weights that go past both ends of their
rem                                    shocks' curves, against a separate integration
rem    backends\chrono\m15_free.ombd   a wheel that drives over a floating bumpy plate.
rem                                    m15_host.cpp finds no momentum
rem
rem  The unit tests hold the maps that must be refused.
rem
rem  The runs share the machine, and so do the checks. `more` ends when all of them have,
rem  but tells nothing of how. So their CSVs are deleted first, and m15_check rejects one
rem  that's missing or short; and each check must have written PASS.
rem
rem  ASCII + CRLF only: cmd mis-splits an LF-only batch file.
rem ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0..\.."

set "EXAMPLES=..\..\OMBD_Specification\Examples"
set "OUT=build\chrono"
set "RUN=start "" /b build\ombd_run.exe"

if not exist build\ombdc.exe (
    echo m15: build\ombdc.exe not found - run ombdc\build.bat first
    exit /b 1
)
if not exist "%OUT%" mkdir "%OUT%"
call backends\chrono\find_cl.bat
if errorlevel 1 exit /b 1

echo === ombdc --backend chrono --adapter ===
build\ombdc.exe --backend chrono --adapter -o "%OUT%" "%EXAMPLES%\wheeled\bump_rig.ombd"
if errorlevel 1 exit /b 1
for %%M in (m15_plane m15_bumps m15_shock m15_free) do (
    build\ombdc.exe --backend chrono --adapter -o "%OUT%" backends\chrono\%%M.ombd
    if errorlevel 1 exit /b 1
)

for %%M in (bump_rig m15_plane m15_bumps m15_shock m15_free) do (
    call backends\chrono\build_model.bat "%OUT%\%%M"
    if errorlevel 1 exit /b 1
)
call backends\chrono\build_model.bat "%OUT%\m15_free" host backends\chrono\m15_host.cpp
if errorlevel 1 exit /b 1
call drivers\batch\build_driver.bat
if errorlevel 1 exit /b 1

echo === m15_check ===
cl /nologo /std:c++17 /O2 /W4 /WX /EHsc /D_CRT_SECURE_NO_WARNINGS /Fo"%OUT%\m15_check.obj" /Fe"%OUT%\m15_check.exe" backends\chrono\m15_check.cpp
if errorlevel 1 (
    echo m15: m15_check FAILED to build
    exit /b 1
)

echo === run ===
del /q "%OUT%\bump_rig*.csv" "%OUT%\m15_*.csv" "%OUT%\m15_*.txt" 2>nul
(
    %RUN% "%OUT%\bump_rig.dll" --drift --out "%OUT%\bump_rig.csv"
    %RUN% "%OUT%\bump_rig.dll" --step 5e-4 --out "%OUT%\bump_rig_half.csv"
    %RUN% "%OUT%\m15_plane.dll" --drift --out "%OUT%\m15_plane.csv"
    %RUN% "%OUT%\m15_bumps.dll" --drift --out "%OUT%\m15_bumps.csv"
    %RUN% "%OUT%\m15_shock.dll" --drift --out "%OUT%\m15_shock.csv"
    build\ombd_run.exe "%OUT%\m15_free.dll" --drift --out "%OUT%\m15_free.csv"
) 2>&1 | more

echo === check ===
(
    start "" /b "%OUT%\m15_check.exe" "%OUT%\bump_rig.csv" >"%OUT%\m15_rig.txt" 2>&1
    start "" /b "%OUT%\m15_check.exe" --half "%OUT%\bump_rig.csv" "%OUT%\bump_rig_half.csv" >"%OUT%\m15_half.txt" 2>&1
    start "" /b "%OUT%\m15_check.exe" --plane "%OUT%\m15_plane.csv" >"%OUT%\m15_plane.txt" 2>&1
    start "" /b "%OUT%\m15_check.exe" --rolls "%OUT%\m15_bumps.csv" >"%OUT%\m15_rolls.txt" 2>&1
    start "" /b "%OUT%\m15_check.exe" --shock "%OUT%\m15_shock.csv" >"%OUT%\m15_shock.txt" 2>&1
    start "" /b "%OUT%\m15_free_host.exe" >"%OUT%\m15_host.txt" 2>&1
    "%OUT%\m15_check.exe" --leans "%OUT%\m15_bumps.csv" >"%OUT%\m15_leans.txt" 2>&1
) | more

set "FAILED="
for %%C in (rig half plane rolls leans shock host) do (
    type "%OUT%\m15_%%C.txt"
    findstr /r /c:"^m[0-9]*_[a-z]*: PASS" "%OUT%\m15_%%C.txt" >nul
    if errorlevel 1 set "FAILED=1"
)
if defined FAILED (
    echo m15: FAIL
    exit /b 1
)
echo m15: PASS
exit /b 0
