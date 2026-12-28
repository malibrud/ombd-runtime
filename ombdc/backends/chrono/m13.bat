@echo off
rem ---------------------------------------------------------------------------
rem  m13.bat -- milestone M13 (Unreal.md U32): joint loads, applied loads and
rem  curved springs, and the first validation against TACOM report 13337, through
rem  ombdc, the Chrono back end and a run.
rem
rem      m13.bat        (after ombdc\build.bat)
rem
rem  Six models:
rem    backends\chrono\m13_joints.ombd   every sort of joint holding a body whose
rem                                      motion has a closed form, with the body on
rem                                      the right and on the left
rem    backends\chrono\m13_switch.ombd   a controller that samples a joint's load,
rem                                      and then changes it
rem    backends\chrono\m13_driven.ombd   joints whose motion is driven
rem    backends\chrono\m13_free.ombd     loads and curved springs on bodies that
rem                                      float free, two of them for zero momentum
rem    backends\chrono\m13_loop.ombd     a driver that depends on a joint's load at
rem                                      the same instant, which ombdc must refuse
rem    Examples\wheeled\rear_suspension.ombd, with its experiment
rem                                      the report's static test: six runs of one
rem                                      build. validation\tacom_static.cpp compares
rem                                      them with the report's printed forces, and
rem                                      reads nothing but the CSVs
rem
rem  The runs share the machine. `more` ends when all of them have, but tells
rem  nothing of how. So their CSVs are deleted first, and the checks reject one
rem  that's missing or short.
rem
rem  ASCII + CRLF only: cmd mis-splits an LF-only batch file.
rem ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0..\.."

set "EXAMPLES=..\..\OMBD_Specification\Examples"
set "OUT=build\chrono"
set "RUN=start "" /b build\ombd_run.exe"
set "RIG=%RUN% "%OUT%\rear_suspension.dll""

if not exist build\ombdc.exe (
    echo m13: build\ombdc.exe not found - run ombdc\build.bat first
    exit /b 1
)
if not exist "%OUT%" mkdir "%OUT%"
call backends\chrono\find_cl.bat
if errorlevel 1 exit /b 1

echo === ombdc --backend chrono --adapter ===
build\ombdc.exe --backend chrono --adapter -o "%OUT%" "%EXAMPLES%\wheeled\rear_suspension.ombd" "%EXAMPLES%\wheeled\rear_suspension_sim.ombd"
if errorlevel 1 exit /b 1
for %%M in (m13_joints m13_switch m13_driven m13_free) do (
    build\ombdc.exe --backend chrono --adapter -o "%OUT%" backends\chrono\%%M.ombd
    if errorlevel 1 exit /b 1
)
set "FAILED="
build\ombdc.exe --backend chrono --adapter -o "%OUT%" backends\chrono\m13_loop.ombd >nul 2>"%OUT%\m13_loop.txt"
if not errorlevel 1 (
    echo m13: ombdc wrote m13_loop, and it must refuse it
    set "FAILED=1"
)
type "%OUT%\m13_loop.txt"
findstr /c:"the driver of 'jPin' depends on a joint's load" "%OUT%\m13_loop.txt" >nul
if errorlevel 1 (
    echo m13: m13_loop must be refused by naming its driver
    set "FAILED=1"
)

for %%M in (rear_suspension m13_joints m13_switch m13_driven m13_free) do (
    call backends\chrono\build_model.bat "%OUT%\%%M"
    if errorlevel 1 exit /b 1
)
call drivers\batch\build_driver.bat
if errorlevel 1 exit /b 1

echo === m13_check, tacom_static ===
cl /nologo /std:c++17 /O2 /W4 /WX /EHsc /D_CRT_SECURE_NO_WARNINGS /Fo"%OUT%\m13_check.obj" /Fe"%OUT%\m13_check.exe" backends\chrono\m13_check.cpp
if errorlevel 1 (
    echo m13: m13_check FAILED to build
    exit /b 1
)
cl /nologo /std:c++17 /O2 /W4 /WX /EHsc /D_CRT_SECURE_NO_WARNINGS /Fo"%OUT%\tacom_static.obj" /Fe"%OUT%\tacom_static.exe" validation\tacom_static.cpp
if errorlevel 1 (
    echo m13: tacom_static FAILED to build
    exit /b 1
)

echo === run ===
del /q "%OUT%\m13_*.csv" "%OUT%\tacom_*.csv" 2>nul
(
    %RIG% --drift --out "%OUT%\tacom_vertical.csv"
    %RIG% --input forward=0.5 --out "%OUT%\tacom_forward.csv"
    %RIG% --input forward=-0.5 --out "%OUT%\tacom_rearward.csv"
    %RIG% --input outward=0.5 --out "%OUT%\tacom_outward.csv"
    %RIG% --input outward=-0.5 --out "%OUT%\tacom_inward.csv"
    %RIG% --input forward=0.5 --input outward=0.5 --out "%OUT%\tacom_both.csv"
) 2>&1 | more
(
    %RUN% "%OUT%\m13_joints.dll" --drift --out "%OUT%\m13_joints.csv"
    %RUN% "%OUT%\m13_switch.dll" --drift --out "%OUT%\m13_switch.csv"
    %RUN% "%OUT%\m13_driven.dll" --drift --out "%OUT%\m13_driven.csv"
    %RUN% "%OUT%\m13_free.dll" --out "%OUT%\m13_free.csv"
) 2>&1 | more

echo === check ===
"%OUT%\m13_check.exe" "%OUT%\m13_joints.csv"
if errorlevel 1 set "FAILED=1"
"%OUT%\m13_check.exe" --switch "%OUT%\m13_switch.csv"
if errorlevel 1 set "FAILED=1"
"%OUT%\m13_check.exe" --driven "%OUT%\m13_driven.csv"
if errorlevel 1 set "FAILED=1"
"%OUT%\m13_check.exe" --free "%OUT%\m13_free.csv"
if errorlevel 1 set "FAILED=1"
"%OUT%\tacom_static.exe" "%OUT%\tacom_vertical.csv" "%OUT%\tacom_forward.csv" "%OUT%\tacom_rearward.csv" "%OUT%\tacom_outward.csv" "%OUT%\tacom_inward.csv" "%OUT%\tacom_both.csv"
if errorlevel 1 set "FAILED=1"
if defined FAILED (
    echo m13: FAIL
    exit /b 1
)
echo m13: PASS
exit /b 0
