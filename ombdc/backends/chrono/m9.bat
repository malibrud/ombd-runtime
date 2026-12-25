@echo off
rem ---------------------------------------------------------------------------
rem  m9.bat -- milestone M9 (Unreal.md U28): the first controllers, fsm and
rem  shift_logic, and a gearbox that shifts, through ombdc, the Chrono back end
rem  and a run.
rem
rem      m9.bat         (after ombdc\build.bat)
rem
rem  Six models:
rem    Examples\AutoShift.ombd           three gears up and back down, a governor and a
rem                                      foot, against a closed form
rem    backends\chrono\m9_free.ombd      a gearbox in housings free on a hinge oblique
rem                                      to the spin axis, against a separate integration;
rem                                      the angular momentum about the hinge stays zero
rem    backends\chrono\m9_lockup.ombd    a converter's lock-up closed and opened by an
rem                                      fsm, likewise
rem    backends\chrono\m9_devices.ombd   m8_free.ombd with its inputs played by an fsm,
rem                                      which changes a clutch and two brakes at a
rem                                      time; m8_check.cpp checks it as m8_free
rem    backends\chrono\m9_pair.ombd      three fsms that read each other: at a shared
rem                                      sample, each reads the values from before it
rem    backends\chrono\m9_conflict.ombd  must fail: two guards of one state come true at
rem                                      once, and the error must name them (D157)
rem
rem  AutoShift and m9_pair also run at a 0.7 ms step, which never fits the samples:
rem  a step is split at each, so nothing else may change.
rem
rem  m9_free and m9_lockup run at a finer step than the reference 1 ms, for the
rem  reasons that m8.bat gives. Their inputs are m9_check.cpp's `changes`: keep the
rem  two in step. m9_devices runs at 1 ms, where a change that takes effect late
rem  would show most.
rem
rem  ASCII + CRLF only: cmd mis-splits an LF-only batch file.
rem ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0..\.."

set "EXAMPLES=..\..\OMBD_Specification\Examples"
set "OUT=build\chrono"
set "FINE=--step 2e-4"
set "ODD=--step 7e-4"
set "FREE=--input throttle=1 --input throttle=0@1.5 --input throttle=0.3@5.5"
set "LOCKUP=--input throttle=1 --input throttle=0.5@2 --input throttle=1@4 --input throttle=0.6@5"

if not exist build\ombdc.exe (
    echo m9: build\ombdc.exe not found - run ombdc\build.bat first
    exit /b 1
)
if not exist "%OUT%" mkdir "%OUT%"
call backends\chrono\find_cl.bat
if errorlevel 1 exit /b 1

echo === ombdc --backend chrono --adapter ===
build\ombdc.exe --backend chrono --adapter -o "%OUT%" "%EXAMPLES%\AutoShift.ombd"
if errorlevel 1 exit /b 1
for %%M in (m9_free m9_lockup m9_devices m9_pair m9_conflict) do (
    build\ombdc.exe --backend chrono --adapter -o "%OUT%" backends\chrono\%%M.ombd
    if errorlevel 1 exit /b 1
)

for %%M in (autoShift m9_free m9_lockup m9_devices m9_pair m9_conflict) do (
    call backends\chrono\build_model.bat "%OUT%\%%M"
    if errorlevel 1 exit /b 1
)
call drivers\batch\build_driver.bat
if errorlevel 1 exit /b 1

echo === m9_check ===
cl /nologo /std:c++17 /O2 /W4 /WX /D_CRT_SECURE_NO_WARNINGS /Fo"%OUT%\m9_check.obj" /Fe"%OUT%\m9_check.exe" backends\chrono\m9_check.cpp
if errorlevel 1 (
    echo m9: m9_check FAILED to build
    exit /b 1
)

cl /nologo /std:c++17 /O2 /W4 /WX /D_CRT_SECURE_NO_WARNINGS /Fo"%OUT%\m8_check.obj" /Fe"%OUT%\m8_check.exe" backends\chrono\m8_check.cpp
if errorlevel 1 (
    echo m9: m8_check FAILED to build
    exit /b 1
)

echo === run ===
"build\ombd_run.exe" "%OUT%\autoShift.dll" --drift --out "%OUT%\autoshift.csv"
if errorlevel 1 exit /b 1
"build\ombd_run.exe" "%OUT%\autoShift.dll" %ODD% --drift --out "%OUT%\autoshift_odd.csv"
if errorlevel 1 exit /b 1
"build\ombd_run.exe" "%OUT%\m9_free.dll" %FREE% %FINE% --drift --out "%OUT%\m9_free.csv"
if errorlevel 1 exit /b 1
"build\ombd_run.exe" "%OUT%\m9_lockup.dll" %LOCKUP% %FINE% --drift --out "%OUT%\m9_lockup.csv"
if errorlevel 1 exit /b 1
"build\ombd_run.exe" "%OUT%\m9_devices.dll" --drift --out "%OUT%\m9_devices.csv"
if errorlevel 1 exit /b 1
"build\ombd_run.exe" "%OUT%\m9_pair.dll" --out "%OUT%\m9_pair.csv"
if errorlevel 1 exit /b 1
"build\ombd_run.exe" "%OUT%\m9_pair.dll" %ODD% --out "%OUT%\m9_pair_odd.csv"
if errorlevel 1 exit /b 1

set "FAILED="
"build\ombd_run.exe" "%OUT%\m9_conflict.dll" --out "%OUT%\m9_conflict.csv" 2>"%OUT%\m9_conflict.txt"
if not errorlevel 1 (
    echo m9: m9_conflict ran to its end, and it must not
    set "FAILED=1"
)
type "%OUT%\m9_conflict.txt"
findstr /c:"the fsm 'chooser', in state 'busy' at t = 0.500000 s, has two guards that are true" "%OUT%\m9_conflict.txt" >nul
if errorlevel 1 (
    echo m9: m9_conflict must fail at 0.5 s, by naming its fsm, state and guards
    set "FAILED=1"
)

echo === check ===
"%OUT%\m9_check.exe" "%OUT%\autoshift.csv"
if errorlevel 1 set "FAILED=1"
"%OUT%\m9_check.exe" "%OUT%\autoshift_odd.csv"
if errorlevel 1 set "FAILED=1"
"%OUT%\m9_check.exe" --free "%OUT%\m9_free.csv"
if errorlevel 1 set "FAILED=1"
"%OUT%\m9_check.exe" --lockup "%OUT%\m9_lockup.csv"
if errorlevel 1 set "FAILED=1"
"%OUT%\m8_check.exe" --devices "%OUT%\m9_devices.csv"
if errorlevel 1 set "FAILED=1"
"%OUT%\m9_check.exe" --pair "%OUT%\m9_pair.csv"
if errorlevel 1 set "FAILED=1"
"%OUT%\m9_check.exe" --pair "%OUT%\m9_pair_odd.csv"
if errorlevel 1 set "FAILED=1"
if defined FAILED (
    echo m9: FAIL
    exit /b 1
)
echo m9: PASS
exit /b 0
