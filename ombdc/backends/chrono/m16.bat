@echo off
rem ---------------------------------------------------------------------------
rem  m16.bat -- milestone M16 (Unreal.md U35): run-flat inserts, and TACOM report
rem  13337's vehicle on its obstacle course, through ombdc, the Chrono back end and a run.
rem
rem      m16.bat        (after ombdc\build.bat)
rem
rem  Five models:
rem    Examples\wheeled\m1037_course.ombd
rem                                    the vehicle on the course. m16_check works its forces
rem                                    out again from its motion, and compares it with itself at
rem                                    half the step. validation\tacom_course compares it with
rem                                    the report, over the first bump
rem    backends\chrono\m16_rig.ombd    one corner over that bump at 264 in/s, onto its insert,
rem                                    against a separate integration, and itself at half the step
rem    backends\chrono\m16_press.ombd  four wheels at rest, three of them on inserts
rem    backends\chrono\m16_slide.ombd  wheels that slide and slip on their inserts, and one
rem                                    pressed onto a slope
rem    backends\chrono\m16_free.ombd   a wheel on its insert, over a floating plate.
rem                                    m16_host.cpp finds no momentum
rem
rem  The unit tests hold the inserts that must be refused.
rem
rem  It takes about two minutes, nearly all of it the course's own run of 18 s. The runs share
rem  the machine, and so do the checks. `more` ends when all of them have, but tells nothing of
rem  how. So their CSVs are deleted first, and the checks reject one that's missing or short;
rem  and each check must have written PASS.
rem
rem  ASCII + CRLF only: cmd mis-splits an LF-only batch file.
rem ---------------------------------------------------------------------------
setlocal
cd /d "%~dp0..\.."

set "EXAMPLES=..\..\OMBD_Specification\Examples"
set "OUT=build\chrono"
set "RUN=start "" /b build\ombd_run.exe"

if not exist build\ombdc.exe (
    echo m16: build\ombdc.exe not found - run ombdc\build.bat first
    exit /b 1
)
if not exist "%OUT%" mkdir "%OUT%"
call backends\chrono\find_cl.bat
if errorlevel 1 exit /b 1

echo === ombdc --backend chrono --adapter ===
build\ombdc.exe --backend chrono --adapter -o "%OUT%" "%EXAMPLES%\wheeled\m1037_course.ombd" "%EXAMPLES%\wheeled\m1037_course_sim.ombd"
if errorlevel 1 exit /b 1
for %%M in (m16_rig m16_press m16_slide m16_free) do (
    build\ombdc.exe --backend chrono --adapter -o "%OUT%" backends\chrono\%%M.ombd
    if errorlevel 1 exit /b 1
)

for %%M in (m1037_course m16_rig m16_press m16_slide m16_free) do (
    call backends\chrono\build_model.bat "%OUT%\%%M"
    if errorlevel 1 exit /b 1
)
call backends\chrono\build_model.bat "%OUT%\m16_free" host backends\chrono\m16_host.cpp
if errorlevel 1 exit /b 1
call drivers\batch\build_driver.bat
if errorlevel 1 exit /b 1

echo === m16_check, tacom_course ===
for %%C in (backends\chrono\m16_check validation\tacom_course) do (
    cl /nologo /std:c++17 /O2 /W4 /WX /EHsc /D_CRT_SECURE_NO_WARNINGS /Fo"%OUT%\%%~nC.obj" /Fe"%OUT%\%%~nC.exe" %%C.cpp
    if errorlevel 1 (
        echo m16: %%C FAILED to build
        exit /b 1
    )
)

echo === run ===
del /q "%OUT%\m16_*.csv" "%OUT%\m16_*.txt" 2>nul
(
    %RUN% "%OUT%\m1037_course.dll" --step 0.001 --horizon 8 --out "%OUT%\m16_course_half.csv"
    %RUN% "%OUT%\m16_rig.dll" --drift --out "%OUT%\m16_rig.csv"
    %RUN% "%OUT%\m16_rig.dll" --step 5e-4 --out "%OUT%\m16_rig_half.csv"
    %RUN% "%OUT%\m16_press.dll" --drift --out "%OUT%\m16_press.csv"
    %RUN% "%OUT%\m16_slide.dll" --drift --out "%OUT%\m16_slide.csv"
    %RUN% "%OUT%\m16_free.dll" --drift --out "%OUT%\m16_free.csv"
    build\ombd_run.exe "%OUT%\m1037_course.dll" --drift --step 0.002 --out "%OUT%\m16_course.csv"
) 2>&1 | more

echo === check ===
(
    start "" /b "%OUT%\m16_check.exe" "%OUT%\m16_rig.csv" >"%OUT%\m16_rig.txt" 2>&1
    start "" /b "%OUT%\m16_check.exe" --half "%OUT%\m16_rig.csv" "%OUT%\m16_rig_half.csv" >"%OUT%\m16_half.txt" 2>&1
    start "" /b "%OUT%\m16_check.exe" --press "%OUT%\m16_press.csv" >"%OUT%\m16_press.txt" 2>&1
    start "" /b "%OUT%\m16_check.exe" --slide "%OUT%\m16_slide.csv" >"%OUT%\m16_slide.txt" 2>&1
    start "" /b "%OUT%\m16_check.exe" --free "%OUT%\m16_free.csv" >"%OUT%\m16_free.txt" 2>&1
    start "" /b "%OUT%\m16_check.exe" --course-half "%OUT%\m16_course.csv" "%OUT%\m16_course_half.csv" >"%OUT%\m16_coursehalf.txt" 2>&1
    start "" /b "%OUT%\tacom_course.exe" "%OUT%\m16_course.csv" >"%OUT%\m16_report.txt" 2>&1
    start "" /b "%OUT%\m16_free_host.exe" >"%OUT%\m16_host.txt" 2>&1
    "%OUT%\m16_check.exe" --course "%OUT%\m16_course.csv" >"%OUT%\m16_course.txt" 2>&1
) | more

set "FAILED="
for %%C in (press slide free host rig half course coursehalf report) do (
    type "%OUT%\m16_%%C.txt"
    findstr /r /c:"^[a-z]*[0-9]*_[a-z]*: PASS" "%OUT%\m16_%%C.txt" >nul
    if errorlevel 1 set "FAILED=1"
)
if defined FAILED (
    echo m16: FAIL
    exit /b 1
)
echo m16: PASS
exit /b 0
