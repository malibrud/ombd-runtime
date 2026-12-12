@echo off
rem ---------------------------------------------------------------------------
rem  m1.bat -- milestone M1 (Unreal.md U16): Examples\Pendulum.ombd through
rem  ombdc, the Chrono back end and a run, accepted on its period.
rem
rem      m1.bat         (after ombdc\build.bat)
rem
rem  Pendulum.ombd hangs at rest and spells no start angle yet (D32), so the
rem  run sets jAxle's angle with ombd_run's --set hook.
rem
rem  ASCII + CRLF only: cmd mis-splits an LF-only batch file.
rem ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0..\.."

set "EXAMPLES=..\..\OMBD_Specification\Examples"
set "OUT=build\chrono"
set THETA0=0.05

if not exist build\ombdc.exe (
    echo m1: build\ombdc.exe not found - run ombdc\build.bat first
    exit /b 1
)
if not exist "%OUT%" mkdir "%OUT%"
call backends\chrono\find_cl.bat
if errorlevel 1 exit /b 1

echo === ombdc --backend chrono --adapter ===
build\ombdc.exe --backend chrono --adapter -o "%OUT%" "%EXAMPLES%\Pendulum.ombd"
if errorlevel 1 exit /b 1

call backends\chrono\build_model.bat "%OUT%\pendulum"
if errorlevel 1 exit /b 1
call drivers\batch\build_driver.bat
if errorlevel 1 exit /b 1

echo === m1_check ===
cl /nologo /std:c++17 /O2 /W4 /WX /D_CRT_SECURE_NO_WARNINGS /Fo"%OUT%\m1_check.obj" /Fe"%OUT%\m1_check.exe" backends\chrono\m1_check.cpp >nul
if errorlevel 1 (
    echo m1: m1_check FAILED to build
    exit /b 1
)

echo === run ===
"build\ombd_run.exe" "%OUT%\pendulum.dll" --set jAxle.angle=%THETA0% --horizon 20 --step 1e-3 --joints --out "%OUT%\pendulum.csv"
if errorlevel 1 exit /b 1

"%OUT%\m1_check.exe" "%OUT%\pendulum.csv" %THETA0%
if errorlevel 1 exit /b 1
endlocal
