@echo off
rem ---------------------------------------------------------------------------
rem  m14.bat -- milestone M14 (Unreal.md U33): the vehicle of TACOM report 13337,
rem  coasting on the flat, through ombdc, the Chrono back end and a run.
rem
rem      m14.bat        (after ombdc\build.bat)
rem
rem  One model, Examples\wheeled\m1037.ombd with its experiment, at 2 ms and at
rem  1 ms. validation\tacom_flat.cpp compares where it settles with a statics
rem  solution of its own and with the report's plots. It reads nothing but the
rem  CSVs. About a minute.
rem
rem  The runs share the machine. `more` ends when both have, but tells nothing of
rem  how. So their CSVs are deleted first, and the check rejects one that's
rem  missing or short.
rem
rem  ASCII + CRLF only: cmd mis-splits an LF-only batch file.
rem ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0..\.."

set "EXAMPLES=..\..\OMBD_Specification\Examples"
set "OUT=build\chrono"
set "RUN=start "" /b build\ombd_run.exe "%OUT%\m1037.dll""

if not exist build\ombdc.exe (
    echo m14: build\ombdc.exe not found - run ombdc\build.bat first
    exit /b 1
)
if not exist "%OUT%" mkdir "%OUT%"
call backends\chrono\find_cl.bat
if errorlevel 1 exit /b 1

echo === ombdc --backend chrono --adapter ===
build\ombdc.exe --backend chrono --adapter -o "%OUT%" "%EXAMPLES%\wheeled\m1037.ombd" "%EXAMPLES%\wheeled\m1037_sim.ombd"
if errorlevel 1 exit /b 1
call backends\chrono\build_model.bat "%OUT%\m1037"
if errorlevel 1 exit /b 1
call drivers\batch\build_driver.bat
if errorlevel 1 exit /b 1

echo === tacom_flat ===
cl /nologo /std:c++17 /O2 /W4 /WX /EHsc /D_CRT_SECURE_NO_WARNINGS /Fo"%OUT%\tacom_flat.obj" /Fe"%OUT%\tacom_flat.exe" validation\tacom_flat.cpp
if errorlevel 1 (
    echo m14: tacom_flat FAILED to build
    exit /b 1
)

echo === run ===
del /q "%OUT%\m14_flat.csv" "%OUT%\m14_fine.csv" 2>nul
(
    %RUN% --drift --step 0.002 --out "%OUT%\m14_flat.csv"
    %RUN% --step 0.001 --out "%OUT%\m14_fine.csv"
) 2>&1 | more

echo === check ===
"%OUT%\tacom_flat.exe" "%OUT%\m14_flat.csv" "%OUT%\m14_fine.csv"
if errorlevel 1 (
    echo m14: FAIL
    exit /b 1
)
echo m14: PASS
exit /b 0
