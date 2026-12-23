@echo off
rem ---------------------------------------------------------------------------
rem  m6.bat -- milestone M6 (Unreal.md U25): the first differential through
rem  ombdc, the Chrono back end and a run.
rem
rem      m6.bat         (after ombdc\build.bat)
rem
rem  Two models, each run at full throttle for 3 s and then closed:
rem    Examples\OpenDiff.ombd        the housings held: the engine's and both
rem                                  wheels' speeds must match their closed form
rem    backends\chrono\m6_free.ombd  the housings free on a hinge oblique to
rem                                  both spin axes: the same, and the angular
rem                                  momentum about the hinge must stay zero
rem  The second runs at 2e-4 s steps, not the driver's 1e-3 s. Its wheels spin at
rem  145 rad/s on housings that turn, and Chrono's rotation update then loses
rem  momentum as the cube of the step: 3e-4 of the crank's at 1e-3 s.
rem
rem  ASCII + CRLF only: cmd mis-splits an LF-only batch file.
rem ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0..\.."

set "EXAMPLES=..\..\OMBD_Specification\Examples"
set "OUT=build\chrono"
set "THROTTLE=--input throttle=1 --input throttle=0@3"

if not exist build\ombdc.exe (
    echo m6: build\ombdc.exe not found - run ombdc\build.bat first
    exit /b 1
)
if not exist "%OUT%" mkdir "%OUT%"
call backends\chrono\find_cl.bat
if errorlevel 1 exit /b 1

echo === ombdc --backend chrono --adapter ===
build\ombdc.exe --backend chrono --adapter -o "%OUT%" "%EXAMPLES%\OpenDiff.ombd"
if errorlevel 1 exit /b 1
build\ombdc.exe --backend chrono --adapter -o "%OUT%" backends\chrono\m6_free.ombd
if errorlevel 1 exit /b 1

call backends\chrono\build_model.bat "%OUT%\openDiff"
if errorlevel 1 exit /b 1
call backends\chrono\build_model.bat "%OUT%\m6_free"
if errorlevel 1 exit /b 1
call drivers\batch\build_driver.bat
if errorlevel 1 exit /b 1

echo === m6_check ===
cl /nologo /std:c++17 /O2 /W4 /WX /D_CRT_SECURE_NO_WARNINGS /Fo"%OUT%\m6_check.obj" /Fe"%OUT%\m6_check.exe" backends\chrono\m6_check.cpp >nul
if errorlevel 1 (
    echo m6: m6_check FAILED to build
    exit /b 1
)

echo === run ===
"build\ombd_run.exe" "%OUT%\openDiff.dll" %THROTTLE% --drift --out "%OUT%\opendiff.csv"
if errorlevel 1 exit /b 1
"build\ombd_run.exe" "%OUT%\m6_free.dll" %THROTTLE% --step 2e-4 --drift --out "%OUT%\m6_free.csv"
if errorlevel 1 exit /b 1

set FAILED=0
"%OUT%\m6_check.exe" "%OUT%\opendiff.csv"
if errorlevel 1 set FAILED=1
"%OUT%\m6_check.exe" --free "%OUT%\m6_free.csv"
if errorlevel 1 set FAILED=1
exit /b %FAILED%
