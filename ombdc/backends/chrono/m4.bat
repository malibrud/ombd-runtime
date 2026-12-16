@echo off
rem ---------------------------------------------------------------------------
rem  m4.bat -- milestone M4 (Unreal.md U23): the first driveline through
rem  ombdc, the Chrono back end and a run.
rem
rem      m4.bat         (after ombdc\build.bat)
rem
rem  Two models, each run at full throttle for 3 s and then closed, which
rem  exercises the driver's --input:
rem    Examples\SpinUp.ombd          the housings held: the speeds must match
rem                                  their closed form
rem    backends\chrono\m4_free.ombd  the housings free to turn, the axis
rem                                  reversed, the gearbox in reverse: the
rem                                  same, and the total angular momentum
rem                                  must stay zero
rem
rem  ASCII + CRLF only: cmd mis-splits an LF-only batch file.
rem ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0..\.."

set "EXAMPLES=..\..\OMBD_Specification\Examples"
set "OUT=build\chrono"
set "THROTTLE=--input throttle=1 --input throttle=0@3"

if not exist build\ombdc.exe (
    echo m4: build\ombdc.exe not found - run ombdc\build.bat first
    exit /b 1
)
if not exist "%OUT%" mkdir "%OUT%"
call backends\chrono\find_cl.bat
if errorlevel 1 exit /b 1

echo === ombdc --backend chrono --adapter ===
build\ombdc.exe --backend chrono --adapter -o "%OUT%" "%EXAMPLES%\SpinUp.ombd"
if errorlevel 1 exit /b 1
build\ombdc.exe --backend chrono --adapter -o "%OUT%" backends\chrono\m4_free.ombd
if errorlevel 1 exit /b 1

call backends\chrono\build_model.bat "%OUT%\spinUp"
if errorlevel 1 exit /b 1
call backends\chrono\build_model.bat "%OUT%\m4_free"
if errorlevel 1 exit /b 1
call drivers\batch\build_driver.bat
if errorlevel 1 exit /b 1

echo === m4_check ===
cl /nologo /std:c++17 /O2 /W4 /WX /D_CRT_SECURE_NO_WARNINGS /Fo"%OUT%\m4_check.obj" /Fe"%OUT%\m4_check.exe" backends\chrono\m4_check.cpp >nul
if errorlevel 1 (
    echo m4: m4_check FAILED to build
    exit /b 1
)

echo === run ===
"build\ombd_run.exe" "%OUT%\spinUp.dll" %THROTTLE% --drift --out "%OUT%\spinup.csv"
if errorlevel 1 exit /b 1
"build\ombd_run.exe" "%OUT%\m4_free.dll" %THROTTLE% --drift --out "%OUT%\m4_free.csv"
if errorlevel 1 exit /b 1

set FAILED=0
"%OUT%\m4_check.exe" "%OUT%\spinup.csv"
if errorlevel 1 set FAILED=1
"%OUT%\m4_check.exe" --free "%OUT%\m4_free.csv"
if errorlevel 1 set FAILED=1
exit /b %FAILED%
