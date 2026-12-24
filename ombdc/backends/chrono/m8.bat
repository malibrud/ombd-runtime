@echo off
rem ---------------------------------------------------------------------------
rem  m8.bat -- milestone M8 (Unreal.md U27): the first dry-friction devices, a
rem  clutch, a brake and a converter's lock-up, through ombdc, the Chrono back
rem  end and a run.
rem
rem      m8.bat         (after ombdc\build.bat)
rem
rem  Three models, each slipping, holding and letting go:
rem    Examples\ClutchBrake.ombd       a clutch and a brake, against a closed form;
rem                                    what is held must not creep
rem    backends\chrono\m8_lockup.ombd  a torque converter's lock-up clutch, against
rem                                    a separate integration of exact stick-slip
rem    backends\chrono\m8_free.ombd    a clutch, a brake on a floating bracket, and
rem                                    the bracket's strap, in a housing free on a
rem                                    hinge oblique to the spin axis: the same, and
rem                                    the angular momentum about the hinge stays zero
rem
rem  The last two run at a finer step than the reference 1 ms. A command that jumps
rem  takes effect about half a step late, which shows on the light pump; and a body
rem  that spins fast in a turning housing loses momentum in Chrono (U25), as much
rem  with a plain shaft in place of the clutch and no brakes.
rem
rem  The inputs below are m8_check.cpp's `changes`: keep the two in step. Two are out
rem  of range on purpose, a pedal of 3 and an engage of -1: D230 holds them to 1 and 0.
rem
rem  ASCII + CRLF only: cmd mis-splits an LF-only batch file.
rem ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0..\.."

set "EXAMPLES=..\..\OMBD_Specification\Examples"
set "OUT=build\chrono"
set "FINE=--step 2e-4"
set "EXAMPLE=--input pull=1 --input pull=0@1 --input grip=0.5@1 --input pedal=3@2 --input grip=1@3 --input pull=1@3 --input pedal=0.25@4"
set "LOCKUP=--input throttle=1 --input engage=1@1.5 --input engage=-1@3 --input throttle=0@4 --input engage=1@5 --input engage=0.05@6 --input engage=1@7"
set "FREE=--input throttle=1 --input grip=1@1 --input pedal=1@2 --input throttle=0@3 --input throttle=0.3@4 --input throttle=1@5 --input pedal=0.2@5"

if not exist build\ombdc.exe (
    echo m8: build\ombdc.exe not found - run ombdc\build.bat first
    exit /b 1
)
if not exist "%OUT%" mkdir "%OUT%"
call backends\chrono\find_cl.bat
if errorlevel 1 exit /b 1

echo === ombdc --backend chrono --adapter ===
build\ombdc.exe --backend chrono --adapter -o "%OUT%" "%EXAMPLES%\ClutchBrake.ombd"
if errorlevel 1 exit /b 1
for %%M in (m8_lockup m8_free) do (
    build\ombdc.exe --backend chrono --adapter -o "%OUT%" backends\chrono\%%M.ombd
    if errorlevel 1 exit /b 1
)

for %%M in (clutchBrake m8_lockup m8_free) do (
    call backends\chrono\build_model.bat "%OUT%\%%M"
    if errorlevel 1 exit /b 1
)
call drivers\batch\build_driver.bat
if errorlevel 1 exit /b 1

echo === m8_check ===
cl /nologo /std:c++17 /O2 /W4 /WX /D_CRT_SECURE_NO_WARNINGS /Fo"%OUT%\m8_check.obj" /Fe"%OUT%\m8_check.exe" backends\chrono\m8_check.cpp
if errorlevel 1 (
    echo m8: m8_check FAILED to build
    exit /b 1
)

echo === run ===
"build\ombd_run.exe" "%OUT%\clutchBrake.dll" %EXAMPLE% --drift --out "%OUT%\clutchbrake.csv"
if errorlevel 1 exit /b 1
"build\ombd_run.exe" "%OUT%\m8_lockup.dll" %LOCKUP% %FINE% --drift --out "%OUT%\m8_lockup.csv"
if errorlevel 1 exit /b 1
"build\ombd_run.exe" "%OUT%\m8_free.dll" %FREE% %FINE% --drift --out "%OUT%\m8_free.csv"
if errorlevel 1 exit /b 1

set FAILED=0
"%OUT%\m8_check.exe" "%OUT%\clutchbrake.csv"
if errorlevel 1 set FAILED=1
"%OUT%\m8_check.exe" --lockup "%OUT%\m8_lockup.csv"
if errorlevel 1 set FAILED=1
"%OUT%\m8_check.exe" --free "%OUT%\m8_free.csv"
if errorlevel 1 set FAILED=1
if "%FAILED%"=="0" (echo m8: PASS) else echo m8: FAIL
exit /b %FAILED%
