@echo off
rem ---------------------------------------------------------------------------
rem  m3.bat -- milestone M3 (Unreal.md U21): Examples\SpringMass.ombd, the
rem  first force element, through ombdc, the Chrono back end and a run,
rem  accepted on the damped oscillator's closed form.
rem
rem      m3.bat         (after ombdc\build.bat)
rem
rem  The run uses the model's own `simulation` horizon (5 s, about eight
rem  periods) and output period (1 ms), with the driver's default step.
rem  It runs twice: through springMass.dll and ombd_run.exe, then with the
rem  model linked into the driver (U22's static binding). The two CSVs must
rem  match byte for byte.
rem
rem  ASCII + CRLF only: cmd mis-splits an LF-only batch file.
rem ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0..\.."

set "EXAMPLES=..\..\OMBD_Specification\Examples"
set "OUT=build\chrono"

if not exist build\ombdc.exe (
    echo m3: build\ombdc.exe not found - run ombdc\build.bat first
    exit /b 1
)
if not exist "%OUT%" mkdir "%OUT%"
call backends\chrono\find_cl.bat
if errorlevel 1 exit /b 1

echo === ombdc --backend chrono --adapter ===
build\ombdc.exe --backend chrono --adapter -o "%OUT%" "%EXAMPLES%\SpringMass.ombd"
if errorlevel 1 exit /b 1

call backends\chrono\build_model.bat "%OUT%\springMass"
if errorlevel 1 exit /b 1
call drivers\batch\build_driver.bat
if errorlevel 1 exit /b 1

echo === m3_check ===
cl /nologo /std:c++17 /O2 /W4 /WX /D_CRT_SECURE_NO_WARNINGS /Fo"%OUT%\m3_check.obj" /Fe"%OUT%\m3_check.exe" backends\chrono\m3_check.cpp >nul
if errorlevel 1 (
    echo m3: m3_check FAILED to build
    exit /b 1
)

echo === run ===
"build\ombd_run.exe" "%OUT%\springMass.dll" --joints --out "%OUT%\springmass.csv"
if errorlevel 1 exit /b 1

"%OUT%\m3_check.exe" "%OUT%\springmass.csv"
if errorlevel 1 exit /b 1

echo === the same run, linked statically ===
call backends\chrono\build_model.bat "%OUT%\springMass" static
if errorlevel 1 exit /b 1
"%OUT%\springMass_run.exe" --joints --out "%OUT%\springmass_static.csv"
if errorlevel 1 exit /b 1
fc /b "%OUT%\springmass.csv" "%OUT%\springmass_static.csv" >nul
if errorlevel 1 (
    echo m3: the static run differs from the DLL run
    exit /b 1
)
echo m3: the static run matches the DLL run
endlocal
