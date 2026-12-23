@echo off
rem ---------------------------------------------------------------------------
rem  m7.bat -- milestone M7 (Unreal.md U26): the first torque converter through
rem  ombdc, the Chrono back end and a run.
rem
rem      m7.bat         (after ombdc\build.bat)
rem
rem  Three models, each run at full throttle for 4 s and then closed, and each
rem  compared with a separate integration of the converter's law (D227):
rem    Examples\TorqueConverter.ombd  the housings held: stall, coupling, coast
rem    backends\chrono\m7_free.ombd   the housings free on a hinge oblique to the
rem                                   spin axis: the angular momentum about the
rem                                   hinge must stay zero too
rem    backends\chrono\m7_sweep.ombd  the turbine's speed prescribed, so that the
rem                                   two speeds take every pair of signs, and
rem                                   the housings free along the spin axis
rem  A fourth, m7_undefined.ombd, reads 0/0 with no default (D73): it must fail.
rem
rem  ASCII + CRLF only: cmd mis-splits an LF-only batch file.
rem ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0..\.."

set "EXAMPLES=..\..\OMBD_Specification\Examples"
set "OUT=build\chrono"
set "THROTTLE=--input throttle=1 --input throttle=0@4"

if not exist build\ombdc.exe (
    echo m7: build\ombdc.exe not found - run ombdc\build.bat first
    exit /b 1
)
if not exist "%OUT%" mkdir "%OUT%"
call backends\chrono\find_cl.bat
if errorlevel 1 exit /b 1

echo === ombdc --backend chrono --adapter ===
build\ombdc.exe --backend chrono --adapter -o "%OUT%" "%EXAMPLES%\TorqueConverter.ombd"
if errorlevel 1 exit /b 1
for %%M in (m7_free m7_sweep m7_undefined) do (
    build\ombdc.exe --backend chrono --adapter -o "%OUT%" backends\chrono\%%M.ombd
    if errorlevel 1 exit /b 1
)

for %%M in (torqueConverter m7_free m7_sweep m7_undefined) do (
    call backends\chrono\build_model.bat "%OUT%\%%M"
    if errorlevel 1 exit /b 1
)
call drivers\batch\build_driver.bat
if errorlevel 1 exit /b 1

echo === m7_check ===
cl /nologo /std:c++17 /O2 /W4 /WX /D_CRT_SECURE_NO_WARNINGS /Fo"%OUT%\m7_check.obj" /Fe"%OUT%\m7_check.exe" backends\chrono\m7_check.cpp >nul
if errorlevel 1 (
    echo m7: m7_check FAILED to build
    exit /b 1
)

echo === run ===
"build\ombd_run.exe" "%OUT%\torqueConverter.dll" %THROTTLE% --drift --out "%OUT%\torqueconverter.csv"
if errorlevel 1 exit /b 1
"build\ombd_run.exe" "%OUT%\m7_free.dll" %THROTTLE% --drift --out "%OUT%\m7_free.csv"
if errorlevel 1 exit /b 1
"build\ombd_run.exe" "%OUT%\m7_sweep.dll" %THROTTLE% --drift --out "%OUT%\m7_sweep.csv"
if errorlevel 1 exit /b 1

set FAILED=0
"%OUT%\m7_check.exe" "%OUT%\torqueconverter.csv"
if errorlevel 1 set FAILED=1
"%OUT%\m7_check.exe" --free "%OUT%\m7_free.csv"
if errorlevel 1 set FAILED=1
"%OUT%\m7_check.exe" --sweep "%OUT%\m7_sweep.csv"
if errorlevel 1 set FAILED=1

echo === m7_undefined, which must fail and name speed_ratio ===
"build\ombd_run.exe" "%OUT%\m7_undefined.dll" --out "%OUT%\m7_undefined.csv" 2>"%OUT%\m7_undefined.txt"
if not errorlevel 1 (
    echo m7: m7_undefined ran, and it should have failed
    set FAILED=1
)
type "%OUT%\m7_undefined.txt"
findstr /c:"speed_ratio is undefined" "%OUT%\m7_undefined.txt" >nul
if errorlevel 1 (
    echo m7: the error doesn't name speed_ratio
    set FAILED=1
)
if "%FAILED%"=="0" (echo m7: PASS) else echo m7: FAIL
exit /b %FAILED%
