@echo off
rem ---------------------------------------------------------------------------
rem  m2.bat -- milestone M2 (Unreal.md U16): Examples\SliderCrank.ombd, the
rem  first closed loop, through ombdc, the Chrono back end and a run, accepted
rem  on the slider-crank formula and on joint drift.
rem
rem      m2.bat         (after ombdc\build.bat)
rem
rem  The run uses the model's own `simulation` horizon (1 s, five turns) and
rem  output period (1 ms), with ombd_run's default step.
rem
rem  ASCII + CRLF only: cmd mis-splits an LF-only batch file.
rem ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0..\.."

set "EXAMPLES=..\..\OMBD_Specification\Examples"
set "OUT=build\chrono"

if not exist build\ombdc.exe (
    echo m2: build\ombdc.exe not found - run ombdc\build.bat first
    exit /b 1
)
if not exist "%OUT%" mkdir "%OUT%"
call backends\chrono\find_cl.bat
if errorlevel 1 exit /b 1

echo === ombdc --backend chrono --adapter ===
build\ombdc.exe --backend chrono --adapter -o "%OUT%" "%EXAMPLES%\SliderCrank.ombd"
if errorlevel 1 exit /b 1

call backends\chrono\build_model.bat "%OUT%\sliderCrank"
if errorlevel 1 exit /b 1
call drivers\batch\build_driver.bat
if errorlevel 1 exit /b 1

echo === m2_check ===
cl /nologo /std:c++17 /O2 /W4 /WX /D_CRT_SECURE_NO_WARNINGS /Fo"%OUT%\m2_check.obj" /Fe"%OUT%\m2_check.exe" backends\chrono\m2_check.cpp >nul
if errorlevel 1 (
    echo m2: m2_check FAILED to build
    exit /b 1
)

echo === run ===
"build\ombd_run.exe" "%OUT%\sliderCrank.dll" --joints --drift --out "%OUT%\slidercrank.csv"
if errorlevel 1 exit /b 1

"%OUT%\m2_check.exe" "%OUT%\slidercrank.csv"
if errorlevel 1 exit /b 1
endlocal
