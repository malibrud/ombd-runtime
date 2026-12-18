@echo off
rem ---------------------------------------------------------------------------
rem  m5.bat -- milestone M5 (Unreal.md U24): the first bushing through ombdc,
rem  the Chrono back end and a run.
rem
rem      m5.bat         (after ombdc\build.bat)
rem
rem  Two models, each run at full throttle from rest:
rem    Examples\EngineMount.ombd     an engine on one soft mount: its sag and
rem                                  roll must match their closed form
rem    backends\chrono\m5_free.ombd  an engine and a subframe floating free,
rem                                  joined by the mount: their motion must
rem                                  match D224's law integrated apart, and
rem                                  their momentum must stay zero
rem
rem  ASCII + CRLF only: cmd mis-splits an LF-only batch file.
rem ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0..\.."

set "EXAMPLES=..\..\OMBD_Specification\Examples"
set "OUT=build\chrono"
set "THROTTLE=--input throttle=1"

if not exist build\ombdc.exe (
    echo m5: build\ombdc.exe not found - run ombdc\build.bat first
    exit /b 1
)
if not exist "%OUT%" mkdir "%OUT%"
call backends\chrono\find_cl.bat
if errorlevel 1 exit /b 1

echo === ombdc --backend chrono --adapter ===
build\ombdc.exe --backend chrono --adapter -o "%OUT%" "%EXAMPLES%\EngineMount.ombd"
if errorlevel 1 exit /b 1
build\ombdc.exe --backend chrono --adapter -o "%OUT%" backends\chrono\m5_free.ombd
if errorlevel 1 exit /b 1

call backends\chrono\build_model.bat "%OUT%\engineMount"
if errorlevel 1 exit /b 1
call backends\chrono\build_model.bat "%OUT%\m5_free"
if errorlevel 1 exit /b 1
call drivers\batch\build_driver.bat
if errorlevel 1 exit /b 1

echo === m5_check ===
cl /nologo /std:c++17 /O2 /W4 /WX /D_CRT_SECURE_NO_WARNINGS /Fo"%OUT%\m5_check.obj" /Fe"%OUT%\m5_check.exe" backends\chrono\m5_check.cpp >nul
if errorlevel 1 (
    echo m5: m5_check FAILED to build
    exit /b 1
)

echo === run ===
"build\ombd_run.exe" "%OUT%\engineMount.dll" %THROTTLE% --out "%OUT%\enginemount.csv"
if errorlevel 1 exit /b 1
"build\ombd_run.exe" "%OUT%\m5_free.dll" %THROTTLE% --out "%OUT%\m5_free.csv"
if errorlevel 1 exit /b 1

set FAILED=0
"%OUT%\m5_check.exe" "%OUT%\enginemount.csv"
if errorlevel 1 set FAILED=1
"%OUT%\m5_check.exe" --free "%OUT%\m5_free.csv"
if errorlevel 1 set FAILED=1
exit /b %FAILED%
